/*
  Intelligent Chess Board - Robot Controller Firmware
  Hardware: Arduino Uno + CNC Shield V3 + 3x A4988 + 3x NEMA17
            + servo gripper + one limit switch per axis

  Works with dashboard/index.html (Chrome/Edge, Web Serial) or any
  serial terminal at 115200 baud, line ending "Newline". Type "help".

  Motion is non-blocking: every axis has its own trapezoidal speed ramp
  and all three can move at once while serial commands keep working.

  Positions are in steps. Unit conversion (mm, chess squares) is done
  by the dashboard, so the firmware never needs to know your mechanics.

  Protocol (every machine-readable line starts with '@'):
    @BOOT <name> <version>
    @S <state> <x> <y> <z> <tx> <ty> <tz> <vx> <vy> <vz> <limits> <homed> <grip> <gripOn> <enabled>
       state = IDLE | RUN | HOME | ALARM, limits/homed are bitmasks (X=1, Y=2, Z=4)
    @C <X|Y|Z> <speed> <accel> <hspeed> <travel> <backoff> <hdir> <inv> <nc> <home>
    @C G <open> <close> <speed>
    @OK <command>        command accepted
    @ERR <message>       command rejected
    @ALARM <reason>      motion stopped, send "unlock" or "home"
    @HOME <axis> ok <drift|->   drift = steps the switch moved since the last homing
    @HOME <axis> fail <reason>
    @HOME ALL ok
  The character '!' is an emergency stop, acted on as soon as it arrives.
*/

#include <Servo.h>
#include <EEPROM.h>

// ---------- CNC Shield V3 pins ----------
const uint8_t STEP_PIN[3]  = {2, 3, 4};    // X, Y, Z
const uint8_t DIR_PIN[3]   = {5, 6, 7};
const uint8_t LIMIT_PIN[3] = {9, 10, 11};  // X-/X+, Y-/Y+, Z-/Z+ endstop headers
const uint8_t EN_PIN       = 8;            // LOW = drivers enabled
const uint8_t SERVO_PIN    = 12;           // "SpnEn" header (signal only - power the servo from 5 V)
const char    AXIS_CHAR[3] = {'X', 'Y', 'Z'};

const float START_SPEED            = 100;   // steps/s, speed of the first step of a move
const unsigned long JOG_TIMEOUT_MS = 400;   // a jog stops unless it is refreshed this often
const unsigned long STATUS_MOVING_MS = 50;
const unsigned long STATUS_IDLE_MS   = 250;
const long FAR = 100000000L;                // "endless" jog distance when not homed
const uint8_t DEBOUNCE_READS = 4;           // consecutive reads before a switch counts as pressed

// ---------- Settings (saved to EEPROM with "save") ----------
struct AxisCfg {
  float maxSpeed;      // steps/s
  float accel;         // steps/s^2
  float homeSpeed;     // steps/s for the fast seek; the slow seek is 1/5 of this
  long  maxTravel;     // steps from home, 0 = no soft limits
  long  backoff;       // steps to pull off the switch while homing
  int8_t  homeDir;     // -1: switch at the low end, +1: switch at the high end
  uint8_t invertDir;   // 1 = motor turns the wrong way
  uint8_t limitNC;     // 1 = normally-closed switch
  uint8_t homeEnable;  // 0 = skip this axis when homing all
};

struct Config {
  uint16_t magic;
  AxisCfg ax[3];
  uint8_t gripOpen;    // degrees
  uint8_t gripClose;   // degrees
  uint16_t gripSpeed;  // degrees/s, 0 = jump straight to the angle
};

const uint16_t CFG_MAGIC = 0xC5E1;  // change when Config changes so old EEPROM data is ignored
Config cfg;

void loadDefaults() {
  cfg.magic = CFG_MAGIC;
  for (uint8_t i = 0; i < 3; i++) {
    AxisCfg &c = cfg.ax[i];
    c.maxSpeed   = 1000;
    c.accel      = 2000;
    c.homeSpeed  = 500;
    c.maxTravel  = 0;
    c.backoff    = 200;
    c.homeDir    = -1;
    c.invertDir  = 0;
    c.limitNC    = 0;
    c.homeEnable = 1;
  }
  cfg.gripOpen  = 90;
  cfg.gripClose = 30;
  cfg.gripSpeed = 180;
}

void loadConfig() {
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC) loadDefaults();
}

// ---------- Runtime state ----------
enum HomeState : uint8_t { H_NONE, H_SEEK, H_BACKOFF1, H_SLOW, H_BACKOFF2 };

struct Axis {
  long pos;                 // current position, steps
  long target;              // end of the current move
  long pending;             // where to go after stopping (direction reversal)
  bool hasPending;
  int8_t dir;               // direction of travel, 0 = stopped
  float speed;              // current speed, steps/s
  float cap;                // speed limit for the current move
  bool constSpeed;          // no ramp (homing)
  unsigned long lastStepUs;
  unsigned long intervalUs;
  bool limit;               // debounced switch state
  uint8_t limitCount;
  bool homed;
  HomeState home;
  bool hitSwitch;           // homing seek reached the switch
  long drift;
  bool driftValid;
  unsigned long jogUntil;   // millis() deadline, 0 = not jogging
};

Axis ax[3];
bool driversOn = false;
bool alarm = false;
uint8_t homeAllStage = 0;   // 0 = off, 1 = homing Z, 2 = homing X and Y

Servo gripper;
bool gripAttached = false;
float gripPos = 90;
int gripTarget = 90;
unsigned long lastGripMs = 0;

unsigned long lastStatusMs = 0;
bool statusNow = false;

char lineBuf[64];
uint8_t lineLen = 0;

// ---------- Small helpers ----------
int8_t axisIndex(char c) {
  if (c == 'x') return 0;
  if (c == 'y') return 1;
  if (c == 'z') return 2;
  return -1;
}

bool homingActive() {
  if (homeAllStage) return true;
  for (uint8_t i = 0; i < 3; i++) if (ax[i].home != H_NONE) return true;
  return false;
}

bool gripMoving() { return gripAttached && gripPos != gripTarget; }  // updateGrip snaps exactly onto the target

bool busy() {
  for (uint8_t i = 0; i < 3; i++) if (ax[i].dir != 0) return true;
  return homingActive() || gripMoving();
}

void ok(const char *cmd) { Serial.print(F("@OK ")); Serial.println(cmd); statusNow = true; }
void err(const __FlashStringHelper *msg) { Serial.print(F("@ERR ")); Serial.println(msg); }

// ---------- Motion ----------
void setDirPin(uint8_t i, int8_t d) {
  digitalWrite(DIR_PIN[i], ((d > 0) != (bool)cfg.ax[i].invertDir) ? HIGH : LOW);
}

void hardStop(uint8_t i) {
  Axis &a = ax[i];
  a.dir = 0;
  a.speed = 0;
  a.target = a.pos;
  a.hasPending = false;
  a.jogUntil = 0;
}

long stopDistance(uint8_t i) {
  return (long)(ax[i].speed * ax[i].speed / (2.0 * cfg.ax[i].accel)) + 1;
}

// Ramp down to a stop as soon as the acceleration allows.
void decelStop(uint8_t i) {
  Axis &a = ax[i];
  a.hasPending = false;
  a.jogUntil = 0;
  if (a.dir == 0) return;
  if (a.constSpeed) { hardStop(i); return; }  // homing speeds are low enough to stop dead
  long d = stopDistance(i);
  if ((a.target - a.pos) * a.dir > d) a.target = a.pos + a.dir * d;
}

long clampTarget(uint8_t i, long t) {
  if (ax[i].homed && cfg.ax[i].maxTravel > 0) t = constrain(t, 0L, cfg.ax[i].maxTravel);
  return t;
}

void startMove(uint8_t i, long t, float cap, bool constSpeed) {
  Axis &a = ax[i];
  if (a.dir != 0 && constSpeed) hardStop(i);
  a.cap = cap;
  a.constSpeed = constSpeed;

  if (a.dir != 0) {
    // Already moving: keep going if the new target is far enough ahead,
    // otherwise ramp down first and head for the target afterwards.
    if ((t - a.pos) * a.dir >= stopDistance(i)) {
      a.target = t;
      a.hasPending = false;
    } else {
      decelStop(i);
      a.pending = t;
      a.hasPending = true;
    }
    return;
  }

  a.target = t;
  if (t == a.pos) return;
  a.dir = (t > a.pos) ? 1 : -1;
  setDirPin(i, a.dir);
  a.speed = constSpeed ? cap : START_SPEED;
  a.intervalUs = 0;  // first step right away
  a.lastStepUs = micros();
}

void limitAlarm(uint8_t i) {
  for (uint8_t j = 0; j < 3; j++) {
    if (ax[j].dir != 0) ax[j].homed = false;  // a dead stop at speed can lose steps
    hardStop(j);
    ax[j].home = H_NONE;
  }
  ax[i].homed = false;
  homeAllStage = 0;
  alarm = true;
  Serial.print(F("@ALARM limit "));
  Serial.println(AXIS_CHAR[i]);
  statusNow = true;
}

void emergencyStop() {
  for (uint8_t j = 0; j < 3; j++) {
    if (ax[j].dir != 0) ax[j].homed = false;
    hardStop(j);
    ax[j].home = H_NONE;
  }
  homeAllStage = 0;
  alarm = true;
  Serial.println(F("@ALARM estop"));
  statusNow = true;
}

// Takes at most one step if it is due, then works out when the next one is.
void runAxis(uint8_t i) {
  Axis &a = ax[i];
  if (a.dir == 0) return;
  unsigned long now = micros();
  if (now - a.lastStepUs < a.intervalUs) return;

  if (a.limit && a.dir == cfg.ax[i].homeDir) {
    if (a.home == H_SEEK || a.home == H_SLOW) {
      a.hitSwitch = true;
      hardStop(i);
    } else {
      limitAlarm(i);
    }
    return;
  }

  digitalWrite(STEP_PIN[i], HIGH);
  delayMicroseconds(2);  // A4988 needs >= 1 us STEP high
  digitalWrite(STEP_PIN[i], LOW);
  a.pos += a.dir;
  a.lastStepUs = now;

  long remaining = (a.target - a.pos) * a.dir;
  if (remaining <= 0) {
    a.dir = 0;
    a.speed = 0;
    if (a.hasPending) {
      a.hasPending = false;
      startMove(i, a.pending, a.cap, false);
    }
    statusNow = true;
    return;
  }

  float v;
  if (a.constSpeed) {
    v = a.cap;
  } else {
    float A = cfg.ax[i].accel;
    float v2 = a.speed * a.speed;
    v = sqrt(v2 + 2 * A);                        // accelerate
    if (v > a.cap)                               // above the limit: ease down to it
      v = (v2 - 2 * A > a.cap * a.cap) ? sqrt(v2 - 2 * A) : a.cap;
    float stop2 = 2 * A * remaining;             // fastest speed that still stops on target
    if (v * v > stop2) v = sqrt(stop2);
    if (v < START_SPEED) v = START_SPEED;
  }
  a.speed = v;
  a.intervalUs = (unsigned long)(1000000.0 / v);
}

void runAll() {
  runAxis(0);
  runAxis(1);
  runAxis(2);
}

void readLimits() {
  for (uint8_t i = 0; i < 3; i++) {
    Axis &a = ax[i];
    bool raw = (digitalRead(LIMIT_PIN[i]) == LOW) != (bool)cfg.ax[i].limitNC;
    if (!raw) a.limitCount = 0;
    else if (a.limitCount < DEBOUNCE_READS) a.limitCount++;
    bool now = a.limitCount >= DEBOUNCE_READS;
    if (now != a.limit) statusNow = true;
    a.limit = now;
  }
}

// ---------- Homing ----------
// Fast seek -> back off -> slow seek -> back off -> position = home.
long homePosition(uint8_t i) {
  return cfg.ax[i].homeDir > 0 ? cfg.ax[i].maxTravel : 0;
}

void homeFail(uint8_t i, const __FlashStringHelper *why) {
  for (uint8_t j = 0; j < 3; j++) {
    if (ax[j].home != H_NONE) { hardStop(j); ax[j].home = H_NONE; }
  }
  homeAllStage = 0;
  Serial.print(F("@HOME "));
  Serial.print(AXIS_CHAR[i]);
  Serial.print(F(" fail "));
  Serial.println(why);
  statusNow = true;
}

void startHoming(uint8_t i) {
  Axis &a = ax[i];
  AxisCfg &c = cfg.ax[i];
  hardStop(i);
  a.hitSwitch = false;
  if (a.limit) {  // already on the switch: pull off first
    a.home = H_BACKOFF1;
    startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, true);
  } else {
    a.home = H_SEEK;
    long seek = c.maxTravel > 0 ? c.maxTravel + c.maxTravel / 2 : 200000L;
    startMove(i, a.pos + c.homeDir * seek, c.homeSpeed, true);
  }
}

void updateHoming(uint8_t i) {
  Axis &a = ax[i];
  AxisCfg &c = cfg.ax[i];
  if (a.home == H_NONE || a.dir != 0) return;

  switch (a.home) {
    case H_SEEK:
      if (!a.hitSwitch) { homeFail(i, F("switch not found")); return; }
      a.hitSwitch = false;
      a.home = H_BACKOFF1;
      startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, true);
      break;

    case H_BACKOFF1:
      if (a.limit) { homeFail(i, F("switch still pressed after backoff")); return; }
      a.home = H_SLOW;
      startMove(i, a.pos + c.homeDir * c.backoff * 3, max(c.homeSpeed / 5, 20.0f), true);
      break;

    case H_SLOW:
      if (!a.hitSwitch) { homeFail(i, F("switch not found on slow approach")); return; }
      a.hitSwitch = false;
      // Last time the switch tripped at homePosition + homeDir * backoff.
      // Any difference now is steps lost (or gained) since then.
      a.driftValid = a.homed;
      a.drift = a.pos - (homePosition(i) + c.homeDir * c.backoff);
      a.home = H_BACKOFF2;
      startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, true);
      break;

    case H_BACKOFF2:
      a.pos = a.target = homePosition(i);
      a.homed = true;
      a.home = H_NONE;
      Serial.print(F("@HOME "));
      Serial.print(AXIS_CHAR[i]);
      Serial.print(F(" ok "));
      if (a.driftValid) Serial.println(a.drift);
      else Serial.println('-');
      statusNow = true;
      break;

    default:
      break;
  }
}

void startHomeXY() {
  homeAllStage = 2;
  bool any = false;
  for (uint8_t i = 0; i < 2; i++) {
    if (cfg.ax[i].homeEnable) { startHoming(i); any = true; }
  }
  if (!any) homeAllStage = 0;
}

void homeAll() {
  alarm = false;
  if (cfg.ax[2].homeEnable) {  // lift Z clear of the pieces before X/Y move
    homeAllStage = 1;
    startHoming(2);
  } else {
    startHomeXY();
  }
}

void updateHomeAll() {
  if (homeAllStage == 1 && ax[2].home == H_NONE) {
    startHomeXY();
  } else if (homeAllStage == 2 && ax[0].home == H_NONE && ax[1].home == H_NONE) {
    homeAllStage = 0;
    Serial.println(F("@HOME ALL ok"));
    statusNow = true;
  }
}

// ---------- Gripper ----------
void gripTo(int angle) {
  gripTarget = constrain(angle, 0, 180);
  if (!gripAttached) {
    gripper.write((int)gripPos);
    gripper.attach(SERVO_PIN);
    gripAttached = true;
  }
  if (cfg.gripSpeed == 0) {
    gripPos = gripTarget;
    gripper.write(gripTarget);
  }
  lastGripMs = millis();
}

void updateGrip() {
  if (!gripMoving()) return;
  unsigned long now = millis();
  if (now - lastGripMs < 20) return;
  float stepDeg = cfg.gripSpeed * (now - lastGripMs) / 1000.0;
  lastGripMs = now;
  float diff = gripTarget - gripPos;
  if (fabs(diff) <= stepDeg) gripPos = gripTarget;
  else gripPos += (diff > 0 ? stepDeg : -stepDeg);
  gripper.write((int)(gripPos + 0.5));
  if (!gripMoving()) statusNow = true;
}

// ---------- Drivers ----------
void setDrivers(bool on) {
  if (!on) {
    // Motors go limp, so the counted position can no longer be trusted.
    for (uint8_t i = 0; i < 3; i++) {
      hardStop(i);
      ax[i].home = H_NONE;
      ax[i].homed = false;
    }
    homeAllStage = 0;
  }
  digitalWrite(EN_PIN, on ? LOW : HIGH);
  driversOn = on;
}

// ---------- Reports ----------
void printStatus() {
  const char *st = alarm ? "ALARM" : homingActive() ? "HOME" : busy() ? "RUN" : "IDLE";
  uint8_t lim = 0, hom = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (ax[i].limit) lim |= 1 << i;
    if (ax[i].homed) hom |= 1 << i;
  }
  char buf[128];
  snprintf(buf, sizeof(buf), "@S %s %ld %ld %ld %ld %ld %ld %ld %ld %ld %u %u %d %u %u",
           st, ax[0].pos, ax[1].pos, ax[2].pos,
           ax[0].target, ax[1].target, ax[2].target,
           (long)(ax[0].speed * ax[0].dir), (long)(ax[1].speed * ax[1].dir), (long)(ax[2].speed * ax[2].dir),
           lim, hom, (int)(gripPos + 0.5), gripAttached, driversOn);
  Serial.println(buf);
}

void printConfig() {
  char buf[80];
  for (uint8_t i = 0; i < 3; i++) {
    AxisCfg &c = cfg.ax[i];
    snprintf(buf, sizeof(buf), "@C %c %ld %ld %ld %ld %ld %d %u %u %u",
             AXIS_CHAR[i], (long)c.maxSpeed, (long)c.accel, (long)c.homeSpeed,
             c.maxTravel, c.backoff, c.homeDir, c.invertDir, c.limitNC, c.homeEnable);
    Serial.println(buf);
  }
  snprintf(buf, sizeof(buf), "@C G %u %u %u", cfg.gripOpen, cfg.gripClose, cfg.gripSpeed);
  Serial.println(buf);
}

void printHelp() {
  Serial.println(F("--- Chess robot commands (positions in steps) ---"));
  Serial.println(F("move x 100 y 200 z 0   absolute move (any axes)"));
  Serial.println(F("rel x -50              relative move"));
  Serial.println(F("jog x 1 [speed]        jog +1/-1, 0 stops; resend every <400 ms"));
  Serial.println(F("stop                   ramp all axes down"));
  Serial.println(F("! or estop             emergency stop (then unlock)"));
  Serial.println(F("unlock                 clear alarm"));
  Serial.println(F("home [x|y|z]           home all (Z first) or one axis"));
  Serial.println(F("zero [x y z]           set current position as 0"));
  Serial.println(F("setpos x 1000          set current position"));
  Serial.println(F("en 1 / en 0            enable / disable drivers"));
  Serial.println(F("grip <deg>|open|close|off"));
  Serial.println(F("set <x|y|z> speed|accel|hspeed|travel|backoff|hdir|inv|nc|home <v>"));
  Serial.println(F("set g open|close|speed <v>"));
  Serial.println(F("cfg / save / load / defaults"));
  Serial.println(F("status (or ?)          one status line"));
}

// ---------- Command parsing ----------
// Reads "x 100 y -20" or "x100 y-20" into val/has.
bool parseAxisValues(char **tok, uint8_t n, uint8_t first, long *val, bool *has) {
  for (uint8_t k = first; k < n; k++) {
    int8_t i = axisIndex(tok[k][0]);
    if (i < 0) return false;
    const char *num = tok[k] + 1;
    if (*num == '\0') {
      if (++k >= n) return false;
      num = tok[k];
    }
    char *end;
    long v = strtol(num, &end, 10);
    if (*end != '\0') return false;
    val[i] = v;
    has[i] = true;
  }
  return true;
}

bool canMove() {
  if (alarm)          { err(F("alarm active - send unlock or home")); return false; }
  if (!driversOn)     { err(F("drivers disabled - send en 1")); return false; }
  if (homingActive()) { err(F("homing in progress")); return false; }
  return true;
}

bool setAxisValue(uint8_t i, const char *key, float v) {
  AxisCfg &c = cfg.ax[i];
  if      (!strcmp(key, "speed")   && v > 0)  c.maxSpeed = v;
  else if (!strcmp(key, "accel")   && v > 0)  c.accel = v;
  else if (!strcmp(key, "hspeed")  && v > 0)  c.homeSpeed = v;
  else if (!strcmp(key, "travel")  && v >= 0) c.maxTravel = (long)v;
  else if (!strcmp(key, "backoff") && v > 0)  c.backoff = (long)v;
  else if (!strcmp(key, "hdir") && (v == 1 || v == -1)) c.homeDir = (int8_t)v;
  else if (!strcmp(key, "inv"))  c.invertDir = v != 0;
  else if (!strcmp(key, "nc"))   c.limitNC = v != 0;
  else if (!strcmp(key, "home")) c.homeEnable = v != 0;
  else return false;
  return true;
}

void handleLine(char *line) {
  char *tok[10];
  uint8_t n = 0;
  for (char *t = strtok(line, " \t,"); t && n < 10; t = strtok(NULL, " \t,")) tok[n++] = t;
  if (n == 0) return;
  char *cmd = tok[0];

  if (!strcmp(cmd, "move") || !strcmp(cmd, "rel")) {
    if (!canMove()) return;
    long v[3];
    bool has[3] = {false, false, false};
    if (n < 2 || !parseAxisValues(tok, n, 1, v, has)) { err(F("usage: move x <steps> y <steps> z <steps>")); return; }
    bool rel = cmd[0] == 'r';
    for (uint8_t i = 0; i < 3; i++) {
      if (!has[i]) continue;
      Axis &a = ax[i];
      long from = a.hasPending ? a.pending : a.target;
      startMove(i, clampTarget(i, rel ? from + v[i] : v[i]), cfg.ax[i].maxSpeed, false);
      a.jogUntil = 0;
    }
    ok(cmd);
  }
  else if (!strcmp(cmd, "jog")) {
    int8_t i = n >= 3 ? axisIndex(tok[1][0]) : -1;
    if (i < 0) { err(F("usage: jog <x|y|z> <1|-1|0> [speed]")); return; }
    int d = atoi(tok[2]);
    if (d == 0) { decelStop(i); ok(cmd); return; }
    if (!canMove()) return;
    float sp = n >= 4 ? atof(tok[3]) : cfg.ax[i].maxSpeed;
    if (sp <= 0 || sp > cfg.ax[i].maxSpeed) sp = cfg.ax[i].maxSpeed;
    Axis &a = ax[i];
    long t = a.pos + (d > 0 ? FAR : -FAR);
    startMove(i, clampTarget(i, t), sp, false);
    a.jogUntil = millis() + JOG_TIMEOUT_MS;
    ok(cmd);
  }
  else if (!strcmp(cmd, "stop")) {
    for (uint8_t i = 0; i < 3; i++) {
      if (ax[i].home != H_NONE) { hardStop(i); ax[i].home = H_NONE; }
      decelStop(i);
    }
    homeAllStage = 0;
    ok(cmd);
  }
  else if (!strcmp(cmd, "estop")) {
    emergencyStop();
  }
  else if (!strcmp(cmd, "unlock")) {
    alarm = false;
    ok(cmd);
  }
  else if (!strcmp(cmd, "home")) {
    if (!driversOn) { err(F("drivers disabled - send en 1")); return; }
    if (busy() && !gripMoving()) { err(F("busy - stop first")); return; }
    if (n == 1 || !strcmp(tok[1], "all")) {
      homeAll();
    } else {
      int8_t i = axisIndex(tok[1][0]);
      if (i < 0) { err(F("usage: home [x|y|z]")); return; }
      alarm = false;
      startHoming(i);
    }
    ok(cmd);
  }
  else if (!strcmp(cmd, "zero") || !strcmp(cmd, "setpos")) {
    if (busy() && !gripMoving()) { err(F("busy - stop first")); return; }
    long v[3] = {0, 0, 0};
    bool has[3] = {false, false, false};
    if (cmd[0] == 'z') {
      // "zero" = all axes, "zero x z" = just those
      for (uint8_t k = 1; k < n; k++) {
        int8_t i = axisIndex(tok[k][0]);
        if (i >= 0) has[i] = true;
      }
      if (n == 1) has[0] = has[1] = has[2] = true;
    } else if (n < 2 || !parseAxisValues(tok, n, 1, v, has)) {
      err(F("usage: setpos x <steps>"));
      return;
    }
    for (uint8_t i = 0; i < 3; i++) {
      if (!has[i]) continue;
      ax[i].pos = ax[i].target = v[i];
      ax[i].homed = false;  // no longer referenced to the switch
    }
    ok(cmd);
  }
  else if (!strcmp(cmd, "en") || !strcmp(cmd, "e") || !strcmp(cmd, "d")) {
    bool on = (cmd[0] == 'e') && !(n >= 2 && tok[1][0] == '0');
    setDrivers(on);
    ok(cmd);
  }
  else if (!strcmp(cmd, "grip")) {
    if (n < 2) { err(F("usage: grip <deg>|open|close|off")); return; }
    if      (!strcmp(tok[1], "open"))  gripTo(cfg.gripOpen);
    else if (!strcmp(tok[1], "close")) gripTo(cfg.gripClose);
    else if (!strcmp(tok[1], "off"))   { gripper.detach(); gripAttached = false; }
    else gripTo(atoi(tok[1]));
    ok(cmd);
  }
  else if (!strcmp(cmd, "set")) {
    if (n < 4) { err(F("usage: set <x|y|z|g> <key> <value>")); return; }
    float v = atof(tok[3]);
    bool good;
    if (tok[1][0] == 'g') {
      good = true;
      if      (!strcmp(tok[2], "open"))  cfg.gripOpen  = constrain((int)v, 0, 180);
      else if (!strcmp(tok[2], "close")) cfg.gripClose = constrain((int)v, 0, 180);
      else if (!strcmp(tok[2], "speed")) cfg.gripSpeed = constrain((long)v, 0L, 2000L);
      else good = false;
    } else {
      int8_t i = axisIndex(tok[1][0]);
      good = i >= 0 && setAxisValue(i, tok[2], v);
    }
    if (!good) { err(F("bad setting - see help")); return; }
    printConfig();
    ok(cmd);
  }
  else if (!strcmp(cmd, "save"))     { EEPROM.put(0, cfg); ok(cmd); }
  else if (!strcmp(cmd, "load"))     { loadConfig(); printConfig(); ok(cmd); }
  else if (!strcmp(cmd, "defaults")) { loadDefaults(); printConfig(); ok(cmd); }
  else if (!strcmp(cmd, "cfg"))      { printConfig(); ok(cmd); }
  else if (!strcmp(cmd, "status") || !strcmp(cmd, "?")) { statusNow = true; }
  else if (!strcmp(cmd, "help"))     { printHelp(); ok(cmd); }
  else err(F("unknown command - type help"));
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '!') { emergencyStop(); continue; }  // real-time, no newline needed
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      lineLen = 0;
      handleLine(lineBuf);
      return;  // one command per loop keeps the steppers fed
    }
    if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = tolower(c);
  }
}

// ---------- Main ----------
void setup() {
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);
    pinMode(LIMIT_PIN[i], INPUT_PULLUP);  // switch between pin and GND
    digitalWrite(STEP_PIN[i], LOW);
  }
  pinMode(EN_PIN, OUTPUT);

  Serial.begin(115200);
  loadConfig();
  gripPos = gripTarget = cfg.gripOpen;
  setDrivers(true);

  Serial.println(F("@BOOT ChessBot 1.0"));
  printConfig();
  Serial.println(F("Type help for commands"));
  statusNow = true;
}

void loop() {
  readLimits();
  runAll();
  readSerial();
  runAll();

  unsigned long ms = millis();
  for (uint8_t i = 0; i < 3; i++) {
    if (ax[i].jogUntil && (long)(ms - ax[i].jogUntil) > 0) decelStop(i);
    updateHoming(i);
  }
  updateHomeAll();
  updateGrip();
  runAll();

  bool moving = busy();
  if (statusNow || ms - lastStatusMs >= (moving ? STATUS_MOVING_MS : STATUS_IDLE_MS)) {
    printStatus();
    lastStatusMs = ms;
    statusNow = false;
  }
}
