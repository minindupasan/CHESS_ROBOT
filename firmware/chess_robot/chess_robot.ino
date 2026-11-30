/*
  Intelligent Chess Board - Robot Controller Firmware
  Proud work of CSE 2027 First Batch (keep this credit)
  Hardware: Arduino Uno + CNC Shield V3 + 4x A4988 + 4x NEMA17
            + servo gripper + limit switches

  Driver sockets: X axis = two motors on the X and Y sockets (stepped
  together on the same pulse, Y-socket motor mirrored), Y axis = Z socket,
  Z axis = A socket (jumpers A.STP -> D12, A.DIR -> D13).
  Limit switches: X motor 1 -> X- header, X motor 2 -> Y- header (at either
  end of X, each X motor stops on its own switch and the other carries on
  until its switch closes too, which squares the gantry),
  Y axis -> Z- header at the - end, Z+ header at the + end,
  Z axis -> Abort header (A0) at the - end, Hold header (A1) at the + end.
  X far-end switches go on the + headers (X motor 1 -> X+, X motor 2 -> Y+).
  The shield wires each + header to the same pin as its - header, so the
  firmware tells the ends apart by which way the axis was moving when the
  switch closed. Use normally-open switches (they are wired in parallel).

  Works with game_server.py (the webapp's admin page) or any
  serial terminal at 115200 baud, line ending "Newline". Type "help".

  Motion is non-blocking: every axis has its own trapezoidal speed ramp
  and all three can move at once while serial commands keep working.

  Positions are in steps. Unit conversion (mm, chess squares) is done
  by the host. The host's board calibration is stored here too ("cal"),
  so it travels with the machine, but the firmware never uses it itself.

  Protocol (every machine-readable line starts with '@'):
    @BOOT <name> <version>
    @S <state> <x> <y> <z> <tx> <ty> <tz> <vx> <vy> <vz> <limits> <homed> <grip> <gripOn> <enabled> <gripSw>
       state = IDLE | RUN | HOME | ALARM, limits/homed are bitmasks (X=1, Y=2, Z=4)
       limits also has X motor 1 switch = 8, X motor 2 switch = 16,
       switch at the - end = 32 << axis, at the + end = 256 << axis (neither = not known yet)
       gripSw = gripper switches: open = 1, closed = 2
    @C <X|Y|Z> <speed> <accel> <hspeed> <travel> <backoff> <hdir> <inv> <nc> <home>
    @C G <open> <close> <speed>
    @CAL <key> <values..>  board calibration in steps (after "cal" and at boot),
                           ends with "@CAL ok" or "@CAL none"; keys: a1 h8 file rank
                           along ztravel zpick park spm
    @OK <command>        command accepted
    @ERR <message>       command rejected
    @ALARM <reason>      motion stopped, send "unlock" or "home" (limit X- / limit X+ ...)
    @HOME <axis> ok <drift|->   drift = steps the switch moved since the last homing
    @HOME <axis> fail <reason>
    @HOME ALL ok
  The character '!' is an emergency stop, acted on as soon as it arrives.
*/

#include <Servo.h>
#include <EEPROM.h>

// ---------- CNC Shield V3 pins ----------
const uint8_t STEP_PIN[3]  = {2, 4, 12};   // X (X socket), Y (Z socket), Z (A socket)
const uint8_t DIR_PIN[3]   = {5, 7, 13};
const uint8_t X2_STEP_PIN  = 3;            // second X motor, Y socket
const uint8_t X2_DIR_PIN   = 6;
const bool    X2_MIRRORED  = true;         // the two X motors face each other: spin the second one the other way
const uint8_t LIMIT_PIN[3] = {9, 11, A0};  // X motor 1 (X-/X+ headers), Y (Z-/Z+ headers), Z - end (Abort header)
const uint8_t X2_LIMIT_PIN = 10;           // X motor 2 (Y-/Y+ headers)
const uint8_t Z_FAR_LIMIT_PIN = A1;        // Z + end (Hold header)
// X / Y drivers run at 1/8 microstepping (M0 + M1 jumpers): 16-tooth GT2 pulleys = 50 steps/mm.
// Z (A socket) is still full step. Every X / Y number below is in these microsteps.
const uint8_t XY_MICRO = 8;
const long    X_SQUARE_MAX = 80L * XY_MICRO;  // steps one X motor may run on alone while squaring (~13 mm)
const uint8_t EN_PIN       = 8;            // LOW = drivers enabled
const uint8_t SERVO_PIN    = A3;           // "CoolEn" header (signal only - power the servo from 5 V)
const uint8_t GRIP_SW_PIN[2] = {A2, A4};   // gripper open switch (Resume header), closed switch (SDA)
const char    AXIS_CHAR[3] = {'X', 'Y', 'Z'};

const float START_SPEED            = 100;   // steps/s, speed of the first step of a move
const unsigned long JOG_TIMEOUT_MS = 400;   // a jog stops unless it is refreshed this often
const unsigned long STATUS_MOVING_MS = 50;
const unsigned long STATUS_IDLE_MS   = 250;
const long FAR = 100000000L;                // "endless" jog distance when not homed
const unsigned long DEBOUNCE_US = 1500;     // a switch must read pressed this long, unbroken, to count
const unsigned long Z_DEBOUNCE_US = 5000;   // Z switches: longer (their wires run beside the motor
                                            // cables and picked up noise); ~0.1 mm at the Z seek speed
                                            // (filters motor noise and contact bounce on release)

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

const uint16_t CFG_MAGIC = 0xC5E2;  // change when Config changes so old EEPROM data is ignored
Config cfg;

void loadDefaults() {
  cfg.magic = CFG_MAGIC;
  for (uint8_t i = 0; i < 3; i++) {
    AxisCfg &c = cfg.ax[i];
    // X / Y: 1/8 microstep on 16-tooth GT2 pulleys = 50 steps/mm. Z keeps its own (full step).
    c.maxSpeed   = i < 2 ? 4000 : 1000;    // X / Y 80 mm/s: what the Uno's step loop holds steadily
    c.accel      = i < 2 ? 3000 : 800;     // X / Y ~60 mm/s^2: soft ramps so the rig does not jerk
    c.homeSpeed  = i < 2 ? 5000 : 500;     // seek ~100 mm/s on X / Y (ramped up to it); slow approach a fifth, at most 300
    c.maxTravel  = 0;
    c.backoff    = i < 2 ? 480 : 200;   // ~10 mm on X / Y
    c.homeDir    = i == 0 ? 1 : -1;     // X homes at its + switches, Y and Z at their - ones
                                        // (X then sits at its travel: set it, see tools/x_home_plus.py)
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
  bool constSpeed;          // no ramp (the slow homing approach: same speed every trip)
  unsigned long lastStepUs;
  unsigned long intervalUs;
  bool limit;               // debounced switch state
  unsigned long limitSince;  // micros() the pin first read unlike the debounced state, 0 = same
  int8_t limEnd;            // end the pressed switch is at: -1, +1, 0 = not known
  long awaySteps;
  long leaving;             // steps left in which a pressed switch we started on may bounce as it lets go
  uint8_t backTries;        // homing back-off attempts off a pressed switch           // steps taken with a switch pressed that should be falling behind
  bool limitRose;           // a switch closed while this axis was moving (it ran into it)
  bool homed;
  HomeState home;
  bool hitSwitch;           // homing seek reached the switch
  long drift;
  bool driftValid;
  unsigned long jogUntil;   // millis() deadline, 0 = not jogging
};

Axis ax[3];
bool xLim[2];               // debounced X motor 1 / motor 2 switches (ax[0].limit = either)
unsigned long xLimSince[2];
unsigned long zFarSince;
bool zLim[2];               // debounced Z - (Abort, A0) / Z + (Hold, A1) switches
// Which Z pin the home switch is on: learned when Z homing runs into it, so the
// headers do not have to match the labels. Kept in the last EEPROM byte.
const int ZPIN_ADDR = E2END;
// Closed-jaw guard: with the gripper's closed switch pressed (jaws shut on nothing) the tips
// reach their lowest, ~20 mm below open ones, and touch the mat well above the Z travel
// limit. Z then stays at or above zClosedMax (steps; 0 = off). Holding a piece the switch
// stays open, so placing low still works. Own EEPROM slot: "save" writes it, "defaults"
// and Config changes leave it alone.
const int ZCLOSED_ADDR = E2END - 4;
long zClosedMax = 0;
const uint8_t zHomePin = 0; // the Z home (top) switch is on Abort (A0); the bottom one on Hold (A1)
const bool zHomeKnown = true;
int8_t zRosePin = -1;       // pin that closed last
long xSkew = 0;             // steps one X motor has run on alone while squaring (both switches clear = 0)
bool driversOn = false;
bool alarm = false;
uint8_t homeAllStage = 0;   // 0 = off, 1 = homing Z, 2 = homing X and Y

Servo gripper;
bool gripAttached = false;
float gripPos = 90;
int gripTarget = 90;
unsigned long lastGripMs = 0;
bool gripSw[2];             // debounced gripper switches: [0] open, [1] closed
unsigned long gripSwSince[2];
bool jawsShut() { return gripSw[1]; }   // the closed switch: jaws shut on nothing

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

// The gripper is heading into a switch that is already pressed: opening onto
// the open switch, or closing onto the closed one. Moving away is always allowed.
bool gripBlocked() {
  if (!gripMoving()) return false;
  bool closing = (gripTarget > gripPos) == (cfg.gripClose > cfg.gripOpen);
  return gripSw[closing ? 1 : 0];
}

bool busy() {
  for (uint8_t i = 0; i < 3; i++) if (ax[i].dir != 0) return true;
  return homingActive() || gripMoving();
}

void ok(const char *cmd) { Serial.print(F("@OK ")); Serial.println(cmd); statusNow = true; }
void err(const __FlashStringHelper *msg) { Serial.print(F("@ERR ")); Serial.println(msg); }

// ---------- Motion ----------
void setDirPin(uint8_t i, int8_t d) {
  bool fwd = (d > 0) != (bool)cfg.ax[i].invertDir;
  digitalWrite(DIR_PIN[i], fwd ? HIGH : LOW);
  if (i == 0) digitalWrite(X2_DIR_PIN, (fwd != X2_MIRRORED) ? HIGH : LOW);
}

void hardStop(uint8_t i) {
  Axis &a = ax[i];
  a.dir = 0;
  a.speed = 0;
  a.target = a.pos;
  a.hasPending = false;
  a.jogUntil = 0;
  a.limitRose = false;
  a.awaySteps = 0;
  a.leaving = 0;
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

bool jawsShut();
// past the closed-jaw limit, in the direction away from Z home (down)
bool zBelowClosed(long t) { return (t - zClosedMax) * (long)(-cfg.ax[2].homeDir) > 0; }

long clampTarget(uint8_t i, long t) {
  if (ax[i].homed && cfg.ax[i].maxTravel > 0) t = constrain(t, 0L, cfg.ax[i].maxTravel);
  if (i == 2 && ax[2].homed && zClosedMax > 0 && jawsShut() && zBelowClosed(t)) t = zClosedMax;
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
  // Starting on a pressed switch and moving off it: as it lets go it may bounce closed for
  // a moment. That is not a new switch being hit (it used to alarm again right after unlock).
  a.leaving = (a.limit && a.limEnd != a.dir) ? 4L * cfg.ax[i].backoff + 16 : 0;
  if (a.leaving && a.limEnd == 0) a.limEnd = -a.dir;   // standing still, not homed: it is the end we leave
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
  Serial.print(AXIS_CHAR[i]);
  Serial.println(ax[i].limEnd > 0 ? '+' : '-');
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

void homeFail(uint8_t i, const __FlashStringHelper *why);

// Takes at most one step if it is due, then works out when the next one is.
void runAxis(uint8_t i) {
  Axis &a = ax[i];
  if (a.dir == 0) return;
  unsigned long now = micros();
  if (now - a.lastStepUs < a.intervalUs) return;

  // closed-jaw guard: the jaws shut during a move down - stop at the limit
  if (i == 2 && a.home == H_NONE && a.homed && zClosedMax > 0 && a.dir == -cfg.ax[2].homeDir &&
      jawsShut() && zBelowClosed(a.pos + a.dir)) {
    hardStop(2);
    Serial.print(F("@INFO Z stopped at "));
    Serial.print(a.pos);
    Serial.println(F(": jaws closed, the tips would reach the mat (set g zclosed)"));
    statusNow = true;
    return;
  }

  // Seeking the home switch: stop on it. Otherwise never drive further into a
  // pressed switch; driving away from one is fine. X squares itself at either
  // end, homing or not: each X motor stops on its own switch and the other one
  // carries on until its switch closes too. Only then has the axis arrived.
  bool seeking = (a.home == H_SEEK || a.home == H_SLOW) && a.dir == cfg.ax[i].homeDir;
  bool ahead = a.limit && a.limEnd == a.dir;   // pressed switch is at the end we are heading for
  // A switch that closed while moving was run into, whichever end it is thought to
  // be at: moving away never closes a switch. Z has a pin per end, so a mismatch
  // (switch on the other header, or the motor turning the other way) shows up here;
  // without this check the axis would drive on into the switch.
  if (a.limitRose) {
    a.limitRose = false;
    // Closed and open again before this step: the switch chattered. Nothing to act
    // on - if it really is reached, it closes again (and counts as ahead).
    if (!a.limit) goto noRise;
    // Z: the home switch closing again while we move away from it is it chattering as it
    // lets go (the homing back-off), or noise - not a switch at the other end. If it stays
    // pressed, the away-steps check below still stops the axis.
    if (i == 2 && zHomeKnown && zRosePin == (int8_t)zHomePin && a.dir == -cfg.ax[2].homeDir) goto noRise;
    // Still leaving the switch this move started on: it is bouncing as it lets go. (Z: only
    // the pin at the end we are leaving; X / Y share a pin per axis.) If it stays pressed, the
    // away-steps check below stops the axis.
    if (a.leaving > 0) {
      if (i != 2) goto noRise;
      int8_t e0 = zHomePin == 0 ? cfg.ax[2].homeDir : -cfg.ax[2].homeDir;  // end the A0 switch is at
      if (zRosePin >= 0 && (zRosePin == 0 ? e0 : -e0) == -a.dir) goto noRise;
    }
    // (Until 1.21 homing "learned" which Z pin the home switch is on and stored it. With the
    // wiring faulty it learned the wrong one, and then moving off the bottom switch alarmed.
    // The home switch is now always on Abort (A0): a homing that hits the Hold switch fails.)
    if (!ahead) {
      if (a.home != H_NONE) {
        hardStop(i);
        homeFail(i, F("a switch closed at the other end: swap the Abort (-) / Hold (+) headers, or flip hdir / inv"));
      } else {
        limitAlarm(i);
      }
      return;
    }
  }
noRise:
  bool sq1 = i == 0 && ahead && xLim[0], sq2 = i == 0 && ahead && xLim[1];
  if (i == 0 ? (sq1 && sq2) : ahead) {
    if (seeking) {
      a.hitSwitch = true;
      hardStop(i);
    } else {
      limitAlarm(i);
    }
    return;
  }

  if (i == 0) {
    // both X motors on one port write (D2 + D3 = PORTD bits 2, 3), so they never drift apart
    uint8_t m = _BV(2) | _BV(3);
    if (sq1) m &= ~_BV(2);
    if (sq2) m &= ~_BV(3);
    if (sq1 || sq2) {
      if (++xSkew > X_SQUARE_MAX) {  // the other switch never closed: stop before the frame twists
        if (seeking) homeFail(0, sq1 ? F("X motor 2 switch not found (Y- header)") : F("X motor 1 switch not found (X- header)"));
        else limitAlarm(0);
        return;
      }
    }
    PORTD |= m;
    delayMicroseconds(2);  // A4988 needs >= 1 us STEP high
    PORTD &= ~m;
  } else {
    digitalWrite(STEP_PIN[i], HIGH);
    delayMicroseconds(2);
    digitalWrite(STEP_PIN[i], LOW);
  }
  a.pos += a.dir;
  a.lastStepUs = now;
  if (a.leaving > 0) a.leaving--;

  // Moving away from a pressed switch has to let it go within a few mm. If it
  // stays pressed, the switch is not at the end we think it is (e.g. the Z top
  // switch on the Hold header) and we are driving into it: stop.
  if (a.limit && !ahead) {
    if (++a.awaySteps > 4L * cfg.ax[i].backoff + 16) {   // just past the most homing backs off
      if (a.home != H_NONE) {
        hardStop(i);
        homeFail(i, F("switch stayed pressed while moving away from it: check its header (Z: top = Abort, bottom = Hold) or hdir / inv"));
      } else {
        limitAlarm(i);
      }
      return;
    }
  } else {
    a.awaySteps = 0;
  }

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

// Debounced both ways: the reported state only changes once the pin has read the
// other way for DEBOUNCE_US unbroken. A switch chattering as it slowly closes (the
// slow homing approach) or bouncing open again no longer flickers the state.
bool readSwitch(uint8_t pin, uint8_t nc, unsigned long &since, unsigned long debounce = DEBOUNCE_US) {
  static bool state[20];             // by pin number (A0..A5 = 14..19)
  bool raw = (digitalRead(pin) == LOW) != (bool)nc;
  if (raw == state[pin]) { since = 0; return raw; }
  unsigned long now = micros();
  if (since == 0) since = now | 1;   // 0 means "reads the same as the state"
  if (now - since >= debounce) { state[pin] = raw; since = 0; }
  return state[pin];
}

long homePosition(uint8_t i);

// Which end a switch that just closed is at. The - and + switches share a pin,
// so: the end the axis was heading for, or, when it was standing still (switch
// pressed by hand, or already pressed at power-on), the end nearest its
// position if it is homed. Not homed and standing still: not known.
int8_t switchEnd(uint8_t i) {
  Axis &a = ax[i];
  AxisCfg &c = cfg.ax[i];
  if (a.dir != 0) return a.leaving > 0 ? -a.dir : a.dir;
  if (!a.homed) return 0;
  return labs(a.pos - homePosition(i)) <= 4 * c.backoff ? c.homeDir : -c.homeDir;
}

void readLimits() {
  bool x1 = readSwitch(LIMIT_PIN[0], cfg.ax[0].limitNC, xLimSince[0]);
  bool x2 = readSwitch(X2_LIMIT_PIN, cfg.ax[0].limitNC, xLimSince[1]);
  if (x1 != xLim[0] || x2 != xLim[1]) statusNow = true;
  xLim[0] = x1;
  xLim[1] = x2;
  if (!x1 && !x2) xSkew = 0;  // squaring done once both X switches are clear again
  // Z has its two switches on separate pins, so its end is always known.
  bool z1 = readSwitch(LIMIT_PIN[2], cfg.ax[2].limitNC, ax[2].limitSince, Z_DEBOUNCE_US);
  bool z2 = readSwitch(Z_FAR_LIMIT_PIN, cfg.ax[2].limitNC, zFarSince, Z_DEBOUNCE_US);
  // Z cannot be at both ends at once: a second switch closing while the first is still
  // pressed is the first one's wire pulling the other low (seen with a shared ground).
  // Keep the one that was pressed first.
  if (z1 && z2) {
    static bool toldBoth = false;
    if (zLim[1] && !zLim[0]) z1 = false;
    else if (zLim[0] && !zLim[1]) z2 = false;
    if (!toldBoth && (zLim[0] != zLim[1])) {
      Serial.println(F("@INFO Z: both switches read pressed - ignoring the second (check the Z switch wiring)"));
      toldBoth = true;
    }
  }
  // The Z home switch cannot close while a homed Z moves away from it, well clear of it:
  // that reading is noise on its wire (it stopped calibration sweeps with "limit Z-" mid-way).
  // Ignore it there. Heading home, near home, or not homed, it still counts as always.
  // Heading home but still far from it (e.g. lifting a piece), a press must last ZHOME_HOLD_MS:
  // the same noise tripped "limit Z-" mid-lift, 100+ mm below the switch.
  {
    static bool told = false;
    static unsigned long hpSince = 0;
    const unsigned long ZHOME_HOLD_MS = 50;
    Axis &z = ax[2];
    bool far = z.homed && zHomeKnown && labs(z.pos - homePosition(2)) > 4L * cfg.ax[2].backoff;
    bool away = far && z.dir == -cfg.ax[2].homeDir;
    bool &hp = zHomePin == 0 ? z1 : z2;
    if (!hp) hpSince = 0;
    if (far && hp) {
      bool glitch = away;
      if (!away) {
        if (!hpSince) hpSince = millis();
        glitch = millis() - hpSince < ZHOME_HOLD_MS;
      }
      if (glitch) {
        if (!told) { Serial.print(F("@INFO Z home switch glitch ignored at Z ")); Serial.println(z.pos); told = true; }
        hp = false;
      }
    } else if (!far) {
      told = false;
    }
  }
  // Each Z pin gets its own edge: with one switch already pressed (or stuck),
  // "either pressed" never changes when the other one closes, so it would be missed.
  bool zRose = (z1 && !zLim[0]) || (z2 && !zLim[1]);
  if (z1 && !zLim[0]) zRosePin = 0;
  else if (z2 && !zLim[1]) zRosePin = 1;
  if (z1 != zLim[0] || z2 != zLim[1]) statusNow = true;
  zLim[0] = z1;
  zLim[1] = z2;
  int8_t zd = ax[2].dir;
  int8_t e0 = zHomePin == 0 ? cfg.ax[2].homeDir : -cfg.ax[2].homeDir;  // end the A0 switch is at
  int8_t zEnd = (zd != 0 && ((z1 && e0 == zd) || (z2 && -e0 == zd))) ? zd : z1 ? e0 : -e0;  // prefer the end we are heading for
  for (uint8_t i = 0; i < 3; i++) {
    Axis &a = ax[i];
    bool now = i == 0 ? (x1 || x2) : i == 2 ? (z1 || z2) : readSwitch(LIMIT_PIN[i], cfg.ax[i].limitNC, a.limitSince);
    int8_t end = !now ? 0 : i == 2 ? zEnd : now != a.limit ? switchEnd(i) : a.limEnd;
    if (now != a.limit || end != a.limEnd) statusNow = true;
    if (a.dir != 0 && (i == 2 ? zRose : now && !a.limit)) a.limitRose = true;
    a.limit = now;
    a.limEnd = end;
  }
  // Gripper switches are always normally-open.
  for (uint8_t k = 0; k < 2; k++) {
    bool g = readSwitch(GRIP_SW_PIN[k], 0, gripSwSince[k]);
    if (g != gripSw[k]) statusNow = true;
    gripSw[k] = g;
  }
}

// ---------- Homing ----------
// Fast seek -> back off -> slow seek -> back off -> position = home.
// The seek and the back-offs ramp up and down like any move (the rig does not jerk);
// the seek still stops dead on the switch (a ramp down would overrun it). The slow
// approach runs at one constant speed so the switch trips at the same point every time.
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
  a.backTries = 0;
  // Already on the home switch (or on a Z switch we have not learned yet: most
  // likely the home one, as that is where Z rests): pull off first.
  if (a.limit && (a.limEnd != -c.homeDir || (i == 2 && !zHomeKnown))) {
    a.home = H_BACKOFF1;
    startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, false);
  } else {
    a.home = H_SEEK;
    long seek = c.maxTravel > 0 ? c.maxTravel + c.maxTravel / 2 : 200000L;
    startMove(i, a.pos + c.homeDir * seek, c.homeSpeed, false);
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
      startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, false);
      break;

    case H_BACKOFF1:
      if (a.limit) {
        if (++a.backTries < 4) {  // not clear yet: keep backing off a little more
          startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, false);
          return;
        }
        homeFail(i, F("switch still pressed after backing off"));
        return;
      }
      a.home = H_SLOW;
      startMove(i, a.pos + c.homeDir * c.backoff * 3, constrain(c.homeSpeed / 5, 20.0f, 300.0f), true);   // slow approach: precision, whatever the seek speed
      break;

    case H_SLOW:
      if (!a.hitSwitch) { homeFail(i, F("switch not found on slow approach")); return; }
      a.hitSwitch = false;
      // Last time the switch tripped at homePosition + homeDir * backoff.
      // Any difference now is steps lost (or gained) since then.
      a.driftValid = a.homed;
      a.drift = a.pos - (homePosition(i) + c.homeDir * c.backoff);
      a.home = H_BACKOFF2;
      startMove(i, a.pos - c.homeDir * c.backoff, c.homeSpeed, false);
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

// ---------- Last jaw angle (survives a power loss) ----------
// Every grip command's angle is kept in EEPROM, so after a power cut or reset the Uno knows
// whether the jaws were open or holding a piece: at boot the servo is driven straight back to
// that angle (a held piece is gripped again, open jaws stay open - no snap to the open angle).
// Wear levelling: a ring of JAW_N bytes, the newest angle is the one followed by an empty (0xFF)
// byte, so each write touches 2 bytes and each byte sees ~2/JAW_N of the writes.
const int JAW_MAGIC_ADDR = 959;
const int JAW_RING_ADDR = 960;   // 960..991 (board cal ends at 580, the Z guard starts at 1019)
const uint8_t JAW_N = 32;
const uint8_t JAW_MAGIC = 0xA7;
int8_t jawSlot = -1;             // where the newest angle is, -1 = none saved

void jawInit() {
  if (EEPROM.read(JAW_MAGIC_ADDR) != JAW_MAGIC) {          // first boot with this firmware: blank ring
    for (uint8_t k = 0; k < JAW_N; k++) EEPROM.update(JAW_RING_ADDR + k, 0xFF);
    EEPROM.update(JAW_MAGIC_ADDR, JAW_MAGIC);
  }
  jawSlot = -1;
  for (uint8_t k = 0; k < JAW_N; k++) {
    uint8_t v = EEPROM.read(JAW_RING_ADDR + k), nx = EEPROM.read(JAW_RING_ADDR + (k + 1) % JAW_N);
    if (v <= 180 && nx == 0xFF) { jawSlot = k; break; }
  }
}
int jawSaved() { return jawSlot < 0 ? -1 : EEPROM.read(JAW_RING_ADDR + jawSlot); }
void jawSave(int angle) {
  if (angle == jawSaved()) return;                          // no wear when nothing changed
  uint8_t k = jawSlot < 0 ? 0 : (jawSlot + 1) % JAW_N;
  EEPROM.update(JAW_RING_ADDR + (k + 1) % JAW_N, 0xFF);     // the gap after the newest first,
  EEPROM.update(JAW_RING_ADDR + k, (uint8_t)angle);         // then the angle: a cut in between keeps the old one
  jawSlot = k;
}

// ---------- Gripper ----------
// Stop the servo where it is (it holds that angle).
void gripHold() {
  gripTarget = (int)(gripPos + 0.5);
  gripPos = gripTarget;
  gripper.write(gripTarget);
  statusNow = true;
}

void gripTo(int angle) {
  gripTarget = constrain(angle, 0, 180);
  jawSave(gripTarget);
  if (!gripAttached) {
    gripper.write((int)gripPos);
    gripper.attach(SERVO_PIN);
    gripAttached = true;
  }
  if (gripBlocked()) { gripHold(); return; }
  if (cfg.gripSpeed == 0) {
    gripPos = gripTarget;
    gripper.write(gripTarget);
  }
  lastGripMs = millis();
}

void updateGrip() {
  if (!gripMoving()) return;
  if (gripBlocked()) { gripHold(); return; }  // jaws reached the open or closed switch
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
  uint16_t lim = 0;
  uint8_t hom = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (ax[i].limit) lim |= 1 << i;
    if (ax[i].limEnd < 0) lim |= 32 << i;
    if (ax[i].limEnd > 0) lim |= 256 << i;
    if (ax[i].homed) hom |= 1 << i;
  }
  if (xLim[0]) lim |= 8;
  if (xLim[1]) lim |= 16;
  char buf[128];
  snprintf(buf, sizeof(buf), "@S %s %ld %ld %ld %ld %ld %ld %ld %ld %ld %u %u %d %u %u %u",
           st, ax[0].pos, ax[1].pos, ax[2].pos,
           ax[0].target, ax[1].target, ax[2].target,
           (long)(ax[0].speed * ax[0].dir), (long)(ax[1].speed * ax[1].dir), (long)(ax[2].speed * ax[2].dir),
           lim, hom, (int)(gripPos + 0.5), gripAttached, driversOn, gripSw[0] | (gripSw[1] << 1));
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
  snprintf(buf, sizeof(buf), "@C G %u %u %u %ld", cfg.gripOpen, cfg.gripClose, cfg.gripSpeed, zClosedMax);
  Serial.println(buf);
}

void printHelp() {
  Serial.println(F("--- Chess robot commands (positions in steps) ---"));
  Serial.println(F("    Proud work of CSE 2027 First Batch"));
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
  Serial.println(F("set g open|close|speed <v> | set g zclosed <steps> (0 = off)"));
  Serial.println(F("cfg / save / load / defaults"));
  Serial.println(F("status (or ?)          one status line"));
  Serial.println(F("cal / cal set <key> <v..> / cal save / cal clear   board calibration"));
}

// ---------- Board calibration (written by gantry_calibrate.py) ----------
// Kept in its own EEPROM block so "save"/"defaults" never touch it.
// Every key is stored as floats; "cal" prints only the keys that are set.
struct CalKey { const char *name; uint8_t at; uint8_t n; };
const CalKey CAL_KEYS[] = {
  {"a1", 0, 2}, {"h8", 2, 2}, {"file", 4, 2}, {"rank", 6, 2}, {"along", 8, 1},
  {"ztravel", 9, 1}, {"zpick", 10, 1}, {"park", 11, 2}, {"spm", 13, 3},
};
const uint8_t CAL_NKEYS = sizeof(CAL_KEYS) / sizeof(CAL_KEYS[0]);
struct BoardCal { uint16_t magic; uint16_t have; float v[16]; };
const uint16_t BCAL_MAGIC = 0xB0C1;
const int BCAL_ADDR = 512;
BoardCal bcal;

void loadBoardCal() {
  EEPROM.get(BCAL_ADDR, bcal);
  if (bcal.magic != BCAL_MAGIC) { bcal.magic = BCAL_MAGIC; bcal.have = 0; }
}

void printBoardCal() {
  char num[16];
  for (uint8_t k = 0; k < CAL_NKEYS; k++) {
    if (!(bcal.have & (1u << k))) continue;
    Serial.print(F("@CAL "));
    Serial.print(CAL_KEYS[k].name);
    for (uint8_t j = 0; j < CAL_KEYS[k].n; j++) {
      dtostrf(bcal.v[CAL_KEYS[k].at + j], 1, 4, num);
      Serial.print(' ');
      Serial.print(num);
    }
    Serial.println();
  }
  Serial.println(bcal.have ? F("@CAL ok") : F("@CAL none"));
}

// cal | cal set <key> <v..> | cal save | cal clear
void calCommand(char **tok, uint8_t n) {
  if (n == 1) { printBoardCal(); ok(tok[0]); return; }
  if (!strcmp(tok[1], "save")) { EEPROM.put(BCAL_ADDR, bcal); ok(tok[0]); return; }
  if (!strcmp(tok[1], "clear")) { bcal.have = 0; EEPROM.put(BCAL_ADDR, bcal); ok(tok[0]); return; }
  if (!strcmp(tok[1], "set") && n >= 3) {
    for (uint8_t k = 0; k < CAL_NKEYS; k++) {
      if (strcmp(tok[2], CAL_KEYS[k].name)) continue;
      if (n != 3u + CAL_KEYS[k].n) { err(F("cal set: wrong number of values")); return; }
      for (uint8_t j = 0; j < CAL_KEYS[k].n; j++) bcal.v[CAL_KEYS[k].at + j] = atof(tok[3 + j]);
      bcal.have |= 1u << k;
      ok(tok[0]);
      return;
    }
  }
  err(F("usage: cal | cal set a1|h8|file|rank|along|ztravel|zpick|park|spm <v..> | cal save | cal clear"));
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
      else if (!strcmp(tok[2], "zclosed") && v >= 0) zClosedMax = (long)v;
      else good = false;
    } else {
      int8_t i = axisIndex(tok[1][0]);
      good = i >= 0 && setAxisValue(i, tok[2], v);
    }
    if (!good) { err(F("bad setting - see help")); return; }
    printConfig();
    ok(cmd);
  }
  else if (!strcmp(cmd, "save"))     { EEPROM.put(0, cfg); EEPROM.put(ZCLOSED_ADDR, zClosedMax); ok(cmd); }
  else if (!strcmp(cmd, "load"))     { loadConfig(); printConfig(); ok(cmd); }
  else if (!strcmp(cmd, "defaults")) { loadDefaults(); printConfig(); ok(cmd); }
  else if (!strcmp(cmd, "cfg"))      { printConfig(); ok(cmd); }
  else if (!strcmp(cmd, "status") || !strcmp(cmd, "?")) { statusNow = true; }
  else if (!strcmp(cmd, "cal"))      { calCommand(tok, n); }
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
  pinMode(X2_LIMIT_PIN, INPUT_PULLUP);
  pinMode(Z_FAR_LIMIT_PIN, INPUT_PULLUP);
  pinMode(GRIP_SW_PIN[0], INPUT_PULLUP);
  pinMode(GRIP_SW_PIN[1], INPUT_PULLUP);
  pinMode(X2_STEP_PIN, OUTPUT);
  pinMode(X2_DIR_PIN, OUTPUT);
  digitalWrite(X2_STEP_PIN, LOW);
  pinMode(EN_PIN, OUTPUT);

  Serial.begin(115200);
  loadConfig();
  loadBoardCal();
  if (EEPROM.read(ZPIN_ADDR) != 0xFF) EEPROM.update(ZPIN_ADDR, 0xFF);   // forget the old learned pin
  EEPROM.get(ZCLOSED_ADDR, zClosedMax);
  if (zClosedMax < 0 || zClosedMax > 10000000L) zClosedMax = 0;   // blank EEPROM: guard off
  jawInit();
  {
    int j = jawSaved();                       // the jaws as they were before the power went
    gripPos = gripTarget = j >= 0 ? j : cfg.gripOpen;
    if (j >= 0) {                             // hold them there now: a piece in the jaws is gripped again
      gripper.write(j);
      gripper.attach(SERVO_PIN);
      gripAttached = true;
    }
  }
  setDrivers(true);

  Serial.println(F("@BOOT ChessBot 1.26"));
  { int j = jawSaved(); if (j >= 0) { Serial.print(F("@INFO jaws restored to ")); Serial.print(j); Serial.println(j == cfg.gripOpen ? F(" (open)") : F(" (last grip angle)")); } }
  Serial.println(F("@INFO Proud work of CSE 2027 First Batch"));
  printConfig();
  printBoardCal();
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
