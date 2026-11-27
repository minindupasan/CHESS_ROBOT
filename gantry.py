"""
Gantry Link Module
Owns the USB serial port to the Arduino Uno + CNC Shield V3 running
firmware/chess_robot/chess_robot.ino (3 steppers + servo gripper).

* The game loop drives the robot through cmd() / wait_idle().
* The web dashboard gets every serial line through subscribe() (served as
  Server-Sent Events) and sends its own commands through send().
* With no board plugged in, SimGantry speaks the same protocol so the whole
  system can be tried without hardware.
"""

import glob
import queue
import threading
import time

import config

STATUS_FIELDS = 16

# Board calibration keys stored on the Uno (firmware 1.13 "cal") and their value counts.
CAL_KEYS = {"a1": 2, "h8": 2, "file": 2, "rank": 2, "along": 1,
            "ztravel": 1, "zpick": 1, "park": 2, "spm": 3}


class GantryError(Exception):
    pass


def find_port():
    if config.SERIAL_PORT:
        return config.SERIAL_PORT
    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/cu.usbmodem*", "/dev/cu.usbserial*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


class GantryLink:
    def __init__(self, port=None, simulate=False, sim_class=None, fallback=True):
        """sim_class: simulator to use instead of SimGantry (called with the line callback),
        e.g. sim/world.py's WorldGantry, which also drives a rendered camera.
        fallback=False: raise GantryError instead of starting a simulator when no board opens."""
        self.lock = threading.Lock()        # one writer at a time
        self.subscribers = set()
        self.replay = {}                    # @BOOT / @C lines, replayed to new dashboard clients
        self.waiters = set()
        self.status = None                  # last parsed @S line
        self.boot = ""
        self.board_cal = {}                 # last full "cal" listing from the Uno
        self.board_cal_seen = False         # a listing arrived (at boot or after "cal")
        self.on_cal = None                  # called with board_cal after every listing
        self._cal_rows = {}
        self.busy_reason = None             # set while the game loop is driving the robot
        self.home_count = 0                 # +1 on every "@HOME ... ok" (step counters reset; the arm drops its drift guess)
        self.ser = None
        self.sim = None
        self.closed = False

        port = None if simulate else (port or find_port())
        if port:
            try:
                import serial
                self.ser = serial.Serial(port, config.SERIAL_BAUDRATE, timeout=0.2)
                self.port = port
                print(f"[Gantry] Connected to {port} (the Uno resets now)")
                threading.Thread(target=self._read_loop, daemon=True).start()
            except Exception as e:
                print(f"[Gantry] Could not open {port} ({e}). Using the simulator.")
                self.ser = None
        if self.ser is None and not simulate and not fallback:
            raise GantryError(f"no Arduino found ({port or 'no serial port'})")
        if self.ser is None:
            self.port = "simulator"
            self.sim = (sim_class or SimGantry)(self._on_line)
            print("[Gantry] " + ("Running the 3D world simulator." if sim_class else
                                 "No board found - running the built-in simulator."))

    # ---------- incoming ----------
    def _read_loop(self):
        buf = b""
        while not self.closed:
            try:
                chunk = self.ser.read(256)
            except Exception as e:
                if self.closed:
                    break
                print(f"[Gantry] Serial read error: {e}")
                time.sleep(1)
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                try:
                    self._on_line(raw.decode(errors="replace").rstrip("\r"))
                except Exception as e:          # a garbled line must never stop the reader
                    print(f"[Gantry] skipped a bad line ({e})")

    def _on_line(self, line):
        if not line:
            return
        if line.startswith("@S "):
            p = line.split()
            if len(p) >= STATUS_FIELDS and all(v.lstrip("-").isdigit() for v in p[2:13]):
                n = [int(v) for v in p[2:13]]
                self.status = {
                    "state": p[1], "pos": n[0:3], "tgt": n[3:6], "vel": n[6:9],
                    "lim": n[9], "homed": n[10], "en": p[15] == "1",
                    "grip": int(p[13]) if p[13].lstrip("-").isdigit() else None,
                    "grip_on": p[14] == "1",
                    # gripper switches (firmware 1.14+): 1 = jaws fully open, 2 = jaws shut on nothing
                    "grip_sw": int(p[16]) if len(p) > 16 and p[16].isdigit() else None,
                }
        else:
            if line.startswith("@HOME ") and " ok" in line:
                self.home_count += 1
            if line.startswith("@BOOT"):
                self.home_count += 1
                self.boot = line[6:]
                self.replay = {"BOOT": line}
            elif line.startswith("@C "):
                self.replay[line[3]] = line
            elif line.startswith("@CAL "):
                p = line.split()
                if p[1] in ("ok", "none"):
                    self.board_cal, self._cal_rows = self._cal_rows, {}
                    self.board_cal_seen = True
                    if self.on_cal:
                        try:
                            self.on_cal(dict(self.board_cal))
                        except Exception as e:
                            print(f"[Gantry] calibration hook failed: {e}")
                elif len(p) >= 3:
                    try:
                        self._cal_rows[p[1]] = [float(v) for v in p[2:]]
                    except ValueError:
                        pass
        for w in list(self.waiters):
            w(line)
        for q in list(self.subscribers):
            try:
                q.put_nowait(line)
            except queue.Full:
                pass

    def close(self):
        """Lets go of the serial port (or stops the simulator)."""
        self.closed = True
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        if self.sim is not None:
            self.sim.alive = False

    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        self.subscribers.add(q)
        return q

    def unsubscribe(self, q):
        self.subscribers.discard(q)

    # ---------- outgoing ----------
    def send(self, text):
        """Writes raw text (include the newline). '!' alone is the real-time e-stop."""
        with self.lock:
            if self.closed:
                raise GantryError("link closed")
            if self.sim:
                self.sim.receive(text)
            else:
                self.ser.write(text.encode())

    def _wait(self, pred, timeout):
        done = threading.Event()
        box = {}

        def w(line):
            if done.is_set():
                return
            try:
                r = pred(line)
            except Exception as e:
                box["err"] = e
                done.set()
                return
            if r:
                box["ok"] = r
                done.set()

        self.waiters.add(w)
        return done, box, w

    def _finish(self, done, box, w, timeout, what):
        try:
            if not done.wait(timeout):
                raise GantryError(f"timed out waiting for {what}")
            if "err" in box:
                raise box["err"]
            return box["ok"]
        finally:
            self.waiters.discard(w)

    def cmd(self, text, timeout=5.0):
        """Sends one command and waits for its @OK (raises on @ERR / @ALARM)."""
        def pred(line):
            if line.startswith("@OK"):
                return True
            if line.startswith("@ERR"):
                raise GantryError(f"'{text}' rejected: {line[5:]}")
            if line.startswith("@ALARM"):
                raise GantryError(f"alarm: {line[7:]}")
            return False
        done, box, w = self._wait(pred, timeout)
        self.send(text + "\n")
        return self._finish(done, box, w, timeout, f"@OK {text}")

    def read_cal(self, timeout=3.0):
        """Asks the Uno for its stored board calibration: {key: [floats]} ({} if none set).
        Raises GantryError on firmware older than 1.13 (it answers 'unknown command')."""
        def pred(line):
            if line.startswith("@CAL ok") or line.startswith("@CAL none"):
                return True
            if line.startswith("@ERR"):
                raise GantryError(f"'cal' rejected: {line[5:]} (firmware older than 1.13?)")
            return False
        self._cal_rows = {}
        done, box, w = self._wait(pred, timeout)
        self.send("cal\n")
        self._finish(done, box, w, timeout, "@CAL ok")
        time.sleep(0.05)                    # let _on_line swap the rows in
        return dict(self.board_cal)

    def write_cal(self, values):
        """Stores {key: [values]} on the Uno, saves it to EEPROM and reads it back.
        Sends one command at a time and raises GantryError if the read-back differs."""
        for k, v in values.items():
            if k not in CAL_KEYS or len(v) != CAL_KEYS[k]:
                raise GantryError(f"bad calibration entry {k} {v}")
            self.cmd("cal set " + k + " " + " ".join(f"{float(x):.4f}" for x in v))
        self.cmd("cal save")
        back = self.read_cal()
        for k, v in values.items():
            got = back.get(k)
            if not got or any(abs(a - b) > 1e-3 * max(1.0, abs(a)) for a, b in zip(v, got)):
                raise GantryError(f"calibration read-back mismatch for {k}: sent {v}, Uno has {got}")
        return back

    def wait_idle(self, timeout=120.0):
        """Waits for an @S IDLE line with every axis on its target."""
        def pred(line):
            if line.startswith("@ALARM"):
                raise GantryError(f"alarm: {line[7:]}")
            if not line.startswith("@S "):
                return False
            p = line.split()
            if p[1] == "ALARM":
                raise GantryError("machine is in ALARM - unlock and home it")
            return p[1] == "IDLE" and p[2:5] == p[5:8]
        done, box, w = self._wait(pred, timeout)
        self.send("?\n")
        return self._finish(done, box, w, timeout, "IDLE")

    def move(self, x=None, y=None, z=None):
        parts = [f"{a} {int(round(v))}" for a, v in (("x", x), ("y", y), ("z", z)) if v is not None]
        if parts:
            self.cmd("move " + " ".join(parts))
            self.wait_idle()

    def grip(self, what):
        self.cmd(f"grip {what}")
        self.wait_idle()

    def home_all(self, timeout=240.0, on_line=None):
        """Homes every axis (Z first, firmware order) and waits for @HOME ALL ok. Clears an
        alarm (firmware homeAll does) and turns the drivers on first if they are off.
        on_line(text) gets each '@HOME <axis> ok <drift>' line. Raises GantryError on a fail."""
        st = self.status or {}
        if st.get("en") is False:
            self.cmd("en 1")

        def pred(line):
            if line.startswith("@HOME ALL ok"):
                return True
            if line.startswith("@HOME "):
                if " fail" in line:
                    raise GantryError(f"homing failed: {line[6:]}")
                if on_line:
                    on_line(line[6:])
            elif line.startswith("@ERR"):
                raise GantryError(f"'home all' rejected: {line[5:]}")
            elif line.startswith("@ALARM"):
                raise GantryError(f"alarm while homing: {line[7:]}")
            return False
        done, box, w = self._wait(pred, timeout)
        self.send("home all\n")
        self._finish(done, box, w, timeout, "@HOME ALL ok")
        self.wait_idle(30)

    def info(self):
        return {"port": self.port, "boot": self.boot, "status": self.status, "busy": self.busy_reason}


# =====================================================================
# Simulator: speaks the same protocol as firmware/chess_robot.ino.
# Constant-speed motion (no ramps), switches at 0, no lost steps - enough
# to run the game and the dashboard without a board. The browser's own
# simulator (dashboard "Simulator" button) is the detailed one.
# =====================================================================
class SimGantry:
    TICK = 0.02

    def __init__(self, out):
        self.out = out
        self.defaults()
        self.pos = [14000.0, 9000.0, 3000.0]
        self.tgt = [14000.0, 9000.0, 3000.0]
        self.vel = [0.0, 0.0, 0.0]
        self.homed = [False, False, False]
        self.homing = []                    # axes still to home, in order
        self.home_all = False
        self.jog_until = [0.0, 0.0, 0.0]
        self.alarm = False
        self.drivers = True
        self.grip_pos = self.grip_tgt = float(self.g["open"])
        self.grip_on = False
        self.status_now = False
        self.last_status = 0.0
        self.buf = ""
        self.cal = {}                       # stands in for the Uno's EEPROM calibration block
        self.q = queue.Queue()
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def defaults(self):
        self.ax = [dict(speed=1000, accel=2000, hspeed=500, travel=0, backoff=200,
                        hdir=-1, inv=0, nc=0, home=1) for _ in range(3)]
        self.g = dict(open=180, close=0, speed=180)

    def receive(self, text):
        self.q.put(text)

    # ---------- helpers ----------
    def busy(self):
        moving = any(self.pos[i] != self.tgt[i] for i in range(3))
        return moving or bool(self.homing) or (self.grip_on and self.grip_pos != self.grip_tgt)

    def ok(self, c):
        self.out(f"@OK {c}")
        self.status_now = True

    def err(self, m):
        self.out(f"@ERR {m}")

    def can_move(self):
        if self.alarm:
            self.err("alarm active - send unlock or home"); return False
        if not self.drivers:
            self.err("drivers disabled - send en 1"); return False
        if self.homing:
            self.err("homing in progress"); return False
        return True

    def clamp(self, i, t):
        if self.homed[i] and self.ax[i]["travel"] > 0:
            t = max(0, min(t, self.ax[i]["travel"]))
        return t

    def print_cfg(self):
        for i, a in enumerate("XYZ"):
            c = self.ax[i]
            self.out(f"@C {a} {c['speed']} {c['accel']} {c['hspeed']} {c['travel']} {c['backoff']} "
                     f"{c['hdir']} {c['inv']} {c['nc']} {c['home']}")
        self.out(f"@C G {self.g['open']} {self.g['close']} {self.g['speed']}")

    def print_cal(self):
        for k in CAL_KEYS:
            if k in self.cal:
                self.out("@CAL " + k + " " + " ".join(f"{v:.4f}" for v in self.cal[k]))
        self.out("@CAL ok" if self.cal else "@CAL none")

    def print_status(self):
        st = "ALARM" if self.alarm else "HOME" if self.homing else "RUN" if self.busy() else "IDLE"
        p = [int(round(v)) for v in self.pos]
        t = [int(round(v)) for v in self.tgt]
        v = [int(round(x)) for x in self.vel]
        lim = sum(1 << i for i in range(3) if self.pos[i] <= 0)
        lim |= (lim & 7) << 5   # every simulated switch is at the - end
        if lim & 1:
            lim |= 8 | 16   # both X motor switches
        hom = sum(1 << i for i in range(3) if self.homed[i])
        self.out(f"@S {st} {p[0]} {p[1]} {p[2]} {t[0]} {t[1]} {t[2]} {v[0]} {v[1]} {v[2]} "
                 f"{lim} {hom} {int(round(self.grip_pos))} {int(self.grip_on)} {int(self.drivers)} 0")

    def estop(self):
        for i in range(3):
            if self.pos[i] != self.tgt[i]:
                self.homed[i] = False
            self.tgt[i] = self.pos[i]
        self.homing = []
        self.alarm = True
        self.out("@ALARM estop")
        self.status_now = True

    # ---------- commands ----------
    def handle(self, line):
        tok = line.lower().replace(",", " ").split()
        if not tok:
            return
        c = tok[0]
        axis = lambda s: "xyz".find(s[0]) if s else -1

        def axis_values(start):
            vals = {}
            k = start
            while k + 1 < len(tok):
                i = axis(tok[k])
                if i < 0:
                    return None
                vals[i] = float(tok[k + 1])
                k += 2
            return vals if vals and k == len(tok) else None

        if c in ("move", "rel"):
            if not self.can_move():
                return
            vals = axis_values(1)
            if vals is None:
                self.err("usage: move x <steps> y <steps> z <steps>"); return
            for i, v in vals.items():
                self.tgt[i] = self.clamp(i, self.tgt[i] + v if c == "rel" else v)
                self.jog_until[i] = 0
            self.ok(c)
        elif c == "jog":
            i = axis(tok[1]) if len(tok) >= 3 else -1
            if i < 0:
                self.err("usage: jog <x|y|z> <1|-1|0> [speed]"); return
            d = int(tok[2])
            if d == 0:
                self.tgt[i] = self.pos[i]; self.ok(c); return
            if not self.can_move():
                return
            self.tgt[i] = self.clamp(i, self.pos[i] + (1e8 if d > 0 else -1e8))
            self.jog_until[i] = time.time() + 0.4
            self.ok(c)
        elif c == "stop":
            self.tgt = list(self.pos); self.homing = []; self.ok(c)
        elif c == "estop":
            self.estop()
        elif c == "unlock":
            self.alarm = False; self.ok(c)
        elif c == "home":
            if not self.drivers:
                self.err("drivers disabled - send en 1"); return
            self.home_all = len(tok) == 1 or tok[1] == "all"
            if self.home_all:
                self.homing = [2, 0, 1]
            else:
                i = axis(tok[1])
                if i < 0:
                    self.err("usage: home [x|y|z]"); return
                self.homing = [i]
            self.alarm = False
            self.ok(c)
        elif c in ("zero", "setpos"):
            if c == "zero":
                vals = {i: 0.0 for i in ([axis(t) for t in tok[1:]] if len(tok) > 1 else range(3)) if i >= 0}
            else:
                vals = axis_values(1)
                if vals is None:
                    self.err("usage: setpos x <steps>"); return
            for i, v in vals.items():
                self.pos[i] = self.tgt[i] = v
                self.homed[i] = False
            self.ok(c)
        elif c in ("en", "e", "d"):
            on = c[0] == "e" and not (len(tok) >= 2 and tok[1] == "0")
            if not on:
                self.tgt = list(self.pos); self.homing = []; self.homed = [False] * 3
            self.drivers = on
            self.ok(c)
        elif c == "grip":
            if len(tok) < 2:
                self.err("usage: grip <deg>|open|close|off"); return
            arg = tok[1]
            if arg == "off":
                self.grip_on = False
            else:
                self.grip_tgt = float(self.g["open"] if arg == "open" else self.g["close"] if arg == "close" else int(arg))
                self.grip_on = True
            self.ok(c)
        elif c == "set":
            if len(tok) < 4:
                self.err("usage: set <x|y|z|g> <key> <value>"); return
            target = self.g if tok[1][0] == "g" else (self.ax[axis(tok[1])] if axis(tok[1]) >= 0 else None)
            if target is None or tok[2] not in target:
                self.err("bad setting - see help"); return
            target[tok[2]] = int(float(tok[3]))
            self.print_cfg()
            self.ok(c)
        elif c in ("save", "load", "cfg", "help"):
            if c != "save" and c != "help":
                self.print_cfg()
            if c == "help":
                self.out("--- ChessBot simulator (python): same commands as the firmware ---")
            self.ok(c)
        elif c == "defaults":
            self.defaults(); self.print_cfg(); self.ok(c)
        elif c in ("status", "?"):
            self.status_now = True
        elif c == "cal":
            if len(tok) == 1:
                self.print_cal(); self.ok(c)
            elif tok[1] in ("save",):
                self.ok(c)
            elif tok[1] == "clear":
                self.cal = {}; self.ok(c)
            elif tok[1] == "set" and len(tok) >= 3 and tok[2] in CAL_KEYS:
                if len(tok) != 3 + CAL_KEYS[tok[2]]:
                    self.err("cal set: wrong number of values"); return
                self.cal[tok[2]] = [float(v) for v in tok[3:]]
                self.ok(c)
            else:
                self.err("usage: cal | cal set <key> <v..> | cal save | cal clear")
        else:
            self.err("unknown command - type help")

    # ---------- motion ----------
    def _tick(self, dt):
        now = time.time()
        if self.homing:
            i = self.homing[0]
            self.tgt[i] = self.pos[i]
            self.pos[i] = max(0.0, self.pos[i] - self.ax[i]["hspeed"] * 4 * dt)
            self.vel[i] = -self.ax[i]["hspeed"] * 4
            if self.pos[i] <= 0:
                self.pos[i] = self.tgt[i] = 0.0
                self.vel[i] = 0.0
                self.homed[i] = True
                self.homing.pop(0)
                self.out(f"@HOME {'XYZ'[i]} ok 0")
                if not self.homing and self.home_all:
                    self.out("@HOME ALL ok")
                self.status_now = True
            return
        for i in range(3):
            if self.jog_until[i] and now > self.jog_until[i]:
                self.tgt[i] = self.pos[i]; self.jog_until[i] = 0
            d = self.tgt[i] - self.pos[i]
            step = self.ax[i]["speed"] * dt
            if abs(d) <= step:
                self.pos[i] = self.tgt[i]; self.vel[i] = 0.0
            else:
                self.pos[i] += step if d > 0 else -step
                self.vel[i] = self.ax[i]["speed"] * (1 if d > 0 else -1)
        if self.grip_on and self.grip_pos != self.grip_tgt:
            step = self.g["speed"] * dt if self.g["speed"] > 0 else 999
            d = self.grip_tgt - self.grip_pos
            self.grip_pos = self.grip_tgt if abs(d) <= step else self.grip_pos + (step if d > 0 else -step)
            if self.grip_pos == self.grip_tgt:
                self.status_now = True

    def _run(self):
        time.sleep(0.3)
        self.out("@BOOT ChessBot-SIM-PY 1.0")
        self.out("@INFO Proud work of CSE 2027 First Batch")
        self.print_cfg()
        self.print_cal()
        last = time.time()
        while self.alive:
            try:
                while True:
                    text = self.q.get_nowait()
                    for ch in text:
                        if ch == "!":
                            self.estop()
                        elif ch == "\n":
                            line, self.buf = self.buf, ""
                            self.handle(line)
                        elif ch != "\r":
                            self.buf += ch
            except queue.Empty:
                pass
            now = time.time()
            self._tick(now - last)
            last = now
            moving = self.busy()
            if self.status_now or now - self.last_status >= (0.05 if moving else 0.25):
                self.status_now = False
                self.last_status = now
                self.print_status()
            time.sleep(self.TICK)
