"""
Gantry (motor) calibration with the camera: drives the gripper over a grid of
positions, measures where the gripper ArUco markers really are on the mat, and fits
how motor steps map to millimetres on the mat.

Measures
  * steps / mm of X and Y (for the dashboard's "Steps / mm" setting)
  * the angle between the X and Y axes (90 deg = square gantry)
  * how the gantry axes are turned relative to the mat
  * backlash of X and Y (approaching a point from both sides)
  * repeatability (the same point at the start and at the end)
  * how far the gantry is from straight-line motion (fit residuals per point)
Then (touch-off) you jog the gripper fingers onto a1 and then h8. The camera can't
tell a higher marker moving less from a lower one moving more, so its overall scale
is only good to ~1 %; the 350 mm between a1 and h8 makes it exact. From the touch-off
it works out a1 / h8 and the exact square-to-square steps for the game
(gantry_calibration.json).

Before you start
  * The script homes the machine first (Z, then X at its + end, Y at -); --no-home skips it.
  * Put Z at a height where the gripper clears every piece: Z is not moved during the
    sweep (only in the touch-off, by your keys).
  * The whole mat and the gripper markers (IDs 4 and 6) must be in the camera picture.
  * Clear the gantry's path (cables, hands).

    python3 gantry_calibrate.py                                   # Arduino on this computer's USB
    python3 gantry_calibrate.py --server http://<pi-address>:8080 # through the game server on the Pi
    python3 gantry_calibrate.py --x 150 2400 --y 150 2400     # sweep range in steps (default: soft limits)
    python3 gantry_calibrate.py --touch b2 g7 --rotation 1        # touch-off squares, a1 corner (see vision_live)

Keys (camera window, or the terminal)
  q / Esc   stop the machine and quit
  touch-off:  w / s  toward rank 8 / rank 1     a / d  toward the a-file / h-file
              r / f  Z up / down                1 2 3  step size (fine, medium, coarse)
              Enter  the fingers are centred on the square      Esc  skip the touch-off

Output: gantry_motor_calibration.json (everything measured), and, if you agree, the
board calibration (a1 / h8 / square vectors / steps per mm / zPick) written to the
Uno's EEPROM, where the game server reads it at start (and gantry_calibration.json).
Lower the fingers to grabbing height in the touch-off (r / f) to set zPick too.
"""

import argparse
import json
import math
import os
import queue
import threading
import time
import urllib.request

import cv2
import numpy as np
from scipy.optimize import least_squares

import aruco_pose as AP
from board_vision import find_board, rotations_for, square_to_cell
from gantry import GantryError, GantryLink

OUT_FILE = "gantry_motor_calibration.json"
# centres of the corner ArUco markers on the printed mat (mat mm: origin at the 12 x 8 grid's
# corner 0, capture area at +x), measured in vision_snapshots/new_frame.png to +-3 mm
BOARD_MARKER_XY = {2: (-25.0, -25.0), 0: (625.0, -25.0), 3: (625.0, 425.0), 1: (-25.0, 425.0)}
WIN = "Gantry calibration"
CELL = AP.CELL_MM
SIGMA_PX = 0.3            # marker centre noise per point (px), for the fit weights
SIGMA_H = 5.0             # trust in the marker height from its own pose (mm)
FILES = "abcdefgh"


class TermKeys:
    """Single keys typed in the terminal, as well as in the camera window (on macOS the
    OpenCV window often doesn't get the keyboard focus). Enter = 13, Esc = 27."""

    def __init__(self):
        import sys
        self.q, self.on, self.saved = queue.Queue(), False, None
        if not sys.stdin.isatty():
            return
        import atexit, termios, tty
        self.fd = sys.stdin.fileno()
        self.saved = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        self.on = True
        atexit.register(self.stop)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        import select
        while self.on:
            if not select.select([self.fd], [], [], 0.1)[0] or not self.on:
                continue
            ch = os.read(self.fd, 1)
            if ch == b"\x1b":                     # Esc alone, or the start of an arrow-key code
                if select.select([self.fd], [], [], 0.05)[0]:
                    os.read(self.fd, 8)
                    continue
                self.q.put(27)
            elif ch in (b"\n", b"\r"):
                self.q.put(13)
            elif ch:
                self.q.put(ch[0])

    def get(self):
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return 255

    def stop(self):
        """Back to the normal terminal (before input() and at exit)."""
        if self.saved is not None:
            import termios
            self.on = False
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
            self.saved = None


class Abort(Exception):
    pass


_LINK = [None]            # the open controller link, so Ctrl-C can stop the machine


# ================================================================ camera

class Camera:
    """Reads frames in the background; the newest one is always at hand."""

    def __init__(self, index, w, h):
        self.cap = cv2.VideoCapture(index)
        if not self.cap.isOpened():
            raise SystemExit(f"Can't open camera {index}. Try --camera 1, or check the camera permission "
                             "for your terminal (System Settings > Privacy & Security > Camera).")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cond = threading.Condition()
        self.frame, self.t, self.n = None, 0.0, 0
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        fails = 0
        while self.alive:
            ok, f = self.cap.read()
            if not ok or f is None:
                fails += 1
                time.sleep(0.02)
                continue
            fails = 0
            with self.cond:
                self.frame, self.t, self.n = f, time.time(), self.n + 1
                self.cond.notify_all()

    def latest(self, timeout=5.0):
        end = time.time() + timeout
        with self.cond:
            while self.frame is None:
                if not self.cond.wait(max(0.0, end - time.time())):
                    raise SystemExit("The camera gives no pictures.")
            return self.frame

    def frames_after(self, t0, n, timeout):
        """n different frames captured after time t0."""
        out, last, end = [], -1, time.time() + timeout
        with self.cond:
            while len(out) < n and time.time() < end:
                if self.frame is not None and self.t > t0 and self.n != last:
                    out.append(self.frame)
                    last = self.n
                self.cond.wait(0.2)
        return out

    def close(self):
        self.alive = False
        self.cap.release()


# ================================================================ gantry over the game server

class RemoteGantry(GantryLink):
    """Same interface as GantryLink, through game_server.py's /api/serial/* endpoints."""

    def __init__(self, url):
        self.lock = threading.Lock()
        self.subscribers, self.replay, self.waiters = set(), {}, set()
        self.status, self.boot, self.busy_reason = None, "", None
        self.ser = self.sim = None
        self.url = url.rstrip("/")
        self.port = self.url
        try:
            urllib.request.urlopen(self.url + "/api/calibration", timeout=3).read()
        except Exception as e:
            raise SystemExit(f"Can't reach the game server at {self.url} ({e}). Start it first:\n"
                             f"  python3 game_server.py --serial <port> --no-camera")
        threading.Thread(target=self._events, daemon=True).start()

    def _events(self):
        while True:
            try:
                with urllib.request.urlopen(self.url + "/api/serial/events", timeout=60) as r:
                    for raw in r:
                        line = raw.decode(errors="replace").rstrip("\r\n")
                        if line.startswith("data: "):
                            self._on_line(line[6:])
            except Exception as e:                       # server restarted, network blip: retry
                print(f"[gantry] event stream: {e} - reconnecting")
                time.sleep(1)

    def send(self, text):
        req = urllib.request.Request(self.url + "/api/serial/send", data=text.encode(), method="POST")
        try:
            urllib.request.urlopen(req, timeout=5).read()
        except urllib.error.HTTPError as e:
            raise GantryError(f"server refused '{text.strip()}': {e.read().decode(errors='replace')}")
        except urllib.error.URLError as e:
            raise GantryError(f"game server not reachable ({e.reason}): is it still running?")


class Machine:
    """Waits for moves by watching the @S status lines, while the camera window stays live."""

    def __init__(self, link, ui):
        self.link, self.ui = link, ui
        self.q = link.subscribe()
        self.st, self.st_t, self.cfg, self.alarm = None, 0.0, {}, None
        self.home_fail = None
        self.nstat, self.expect, self.mark = 0, None, None   # status lines counted after a command's @OK

    def pump(self):
        while True:
            try:
                line = self.q.get_nowait()
            except queue.Empty:
                return
            p = line.split()
            if line.startswith("@S ") and len(p) >= 16 and all(v.lstrip("-").isdigit() for v in p[2:13]):
                n = [int(v) for v in p[2:13]]
                self.st = {"state": p[1], "pos": n[0:3], "tgt": n[3:6], "homed": n[10]}
                self.st_t = time.time()
                self.nstat += 1
                if p[1] != "ALARM":
                    self.alarm = None
                elif not self.alarm:
                    self.alarm = "active (reason not seen: limit switch or estop)"
            elif self.expect and line.startswith(self.expect):
                self.mark, self.expect = self.nstat, None
            elif line.startswith("@C ") and len(p) >= 11 and p[1] in "XYZ":
                self.cfg[p[1]] = {"speed": float(p[2]), "travel": int(float(p[5]))}
            elif line.startswith("@ALARM"):
                self.alarm = line[7:]
                print("  controller: " + line)
            elif line.startswith("@HOME") or line.startswith("@INFO"):
                print("  " + line[1:])
                if " fail" in line:
                    self.home_fail = line[1:]
            elif line.startswith("@ERR"):
                if "alarm active" in line and not self.alarm:
                    self.alarm = "active (reason not seen: limit switch or estop)"
                print("  controller: " + line)

    def hello(self, timeout=10.0):
        """Status + axis settings. Opening the USB port resets the Uno (~2 s boot), so the
        first requests can get lost: ask again every second."""
        end, asked = time.time() + timeout, 0.0
        while time.time() < end and (self.st is None or "Y" not in self.cfg):
            if time.time() - asked > 1.0:
                self.link.send("?\n")
                self.link.send("cfg\n")
                asked = time.time()
            self.pump()
            self.ui()
            time.sleep(0.05)
        if self.st is None:
            raise SystemExit("No status from the controller: is the firmware running (115200 baud)?")

    def wait_idle(self, since, want=None, timeout=180.0):
        end = time.time() + timeout
        while True:
            self.pump()
            self.ui()
            if self.alarm:
                raise GantryError(f"alarm: {self.alarm}")
            s = self.st
            fresh = (self.nstat > self.mark) if since is None else (self.st_t > since + 0.1)
            if s and fresh and s["state"] == "IDLE" and s["pos"] == s["tgt"]:
                if want is not None and any(w is not None and s["pos"][i] != w for i, w in enumerate(want)):
                    raise GantryError(f"the controller stopped at {s['pos']} instead of {want} (soft limits?)")
                return s["pos"]
            if time.time() > end:
                raise GantryError("timed out waiting for the move to finish")
            time.sleep(0.02)

    def move(self, x=None, y=None, z=None):
        """Like _move, but X / Y moves stay inside the fence (see Fence) when one is set."""
        f = getattr(self, "fence", None)
        if f is None or (x is None and y is None):
            return self._move(x, y, z)
        cur = tuple(self.st["pos"][:2])
        tgt = (cur[0] if x is None else int(round(x)), cur[1] if y is None else int(round(y)))
        far = max(abs(tgt[0] - cur[0]), abs(tgt[1] - cur[1]))
        if f.model() is None and far > Fence.HOP:
            # nothing to predict with yet: go in short hops, each checked where it lands
            for k in range(1, int(math.ceil(far / Fence.HOP))):
                t = k * Fence.HOP / far
                self.move(cur[0] + (tgt[0] - cur[0]) * t, cur[1] + (tgt[1] - cur[1]) * t)
            return self.move(tgt[0], tgt[1], z)
        f.check(cur, tgt)
        if f.last is None or tuple(f.last[0]) != cur:
            f.after(cur)
        before = f.dist(f.last[1]) if f.last and tuple(f.last[0]) == cur else None
        f.moving, f.inside_at_start, f.tripped = True, before is not None and before >= 0, False
        try:
            pos = self._move(x, y, z)
        except GantryError:
            if not f.tripped:
                raise
            pos = None
        finally:
            f.moving = False
        if f.tripped:
            time.sleep(0.3)
            self.link.send("?\n")
            self.wait_idle(time.time())
            self._move(*cur)
            raise Fenced("ID 6 left the board markers during the move: stopped and moved back")
        xy = f.after(pos[:2])
        if xy is not None and f.dist(xy) < 0 and (before is None or f.dist(xy) < before - 1):
            self._move(*cur)
            raise Fenced(f"ID 6 ended {-f.dist(xy):.0f} mm outside the board markers: moved back")
        return pos

    def _move(self, x=None, y=None, z=None):
        parts = [f"{a} {int(round(v))}" for a, v in (("x", x), ("y", y), ("z", z)) if v is not None]
        text = "move " + " ".join(parts)
        self.pump()
        self.expect, self.mark = "@OK move", None   # the firmware echoes only the command word
        self.link.cmd(text)
        # only status lines after this move's @OK count: older ones can still be queued
        end = time.time() + 5
        while self.mark is None and time.time() < end:
            self.pump()
            time.sleep(0.01)
        if self.mark is None:
            raise GantryError(f"no @OK seen for '{text}'")
        return self.wait_idle(None, [None if v is None else int(round(v)) for v in (x, y, z)])

    def home(self):
        self.home_fail = None
        t0 = time.time()
        self.link.cmd("home", timeout=10)
        end, shown = time.time() + 300, 0.0
        while time.time() < end:
            self.pump()
            self.ui()
            s = self.st
            if s and time.time() - shown > 2:
                shown = time.time()
                print(f"  homing: {s['state']} at {s['pos']}, homed axes {['XYZ'[i] for i in range(3) if s['homed'] >> i & 1]}")
            if self.alarm:
                raise GantryError(f"homing failed: {self.alarm}")
            if self.home_fail:
                raise GantryError(self.home_fail)
            if s and self.st_t > t0 + 0.5 and s["state"] == "IDLE" and s["homed"] & 3 == 3:
                return
            time.sleep(0.05)
        raise GantryError("homing timed out")

    def stop(self):
        try:
            self.link.send("stop\n")
        except Exception:
            pass


# ================================================================ fence

class Fenced(GantryError):
    pass


class Fence:
    HOP = 250                                # longest unpredicted move, steps (~40 mm)

    """Keeps the gripper marker (ID 6) inside the polygon of the chessboard corner markers.

    Every X / Y move is checked before it starts against a straight-line model of where
    ID 6 ends up (fitted from where it was seen after every earlier move), the camera
    window stops the machine if ID 6 crosses the polygon during a move, and a move that
    still ends outside is undone. Moving from outside toward the board (leaving home) is
    the one thing allowed outside the polygon."""

    def __init__(self, poly, intr, mat, cam, det, mid, size, margin=0.0, live_tol=8.0):
        poly = np.float64(poly)
        c = poly.mean(0)
        poly = poly[np.argsort(np.arctan2(poly[:, 1] - c[1], poly[:, 0] - c[0]))]
        self.poly, self.intr, self.mat, self.cam, self.det = poly, intr, mat, cam, det
        self.mid, self.size, self.margin, self.live_tol = mid, size, margin, live_tol
        self.samples = []                    # (steps xy, ID 6 mat xy)
        self.h = None                        # ID 6 height above the mat, from its first sightings
        self.hs = []
        self.last = None                     # (steps, xy) of the latest sighting
        self.moving = self.inside_at_start = self.tripped = False

    def dist(self, p):
        """mm inside the polygon (negative = outside), minus the margin."""
        d = []
        n = len(self.poly)
        for i in range(n):
            a, b = self.poly[i], self.poly[(i + 1) % n]
            e = b - a
            d.append((e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0])) / np.linalg.norm(e))
        return float(min(d)) - self.margin       # CCW after the sort: inside is positive

    def xy(self, pts):
        if self.h is None or len(self.hs) < 5:
            pz = AP.marker_pose(pts, self.size, self.intr, self.mat)
            if pz:
                self.hs.append(pz["height"])
                self.h = float(np.median(self.hs))
        if self.h is None:
            return None
        return ray_to_height(centre(pts), self.h, self.intr, self.mat)

    def where(self):
        frames = self.cam.frames_after(time.time() + 0.15, 2, timeout=4)
        pts = [d[self.mid] for f in frames for d in [detect(self.det, f, [self.mid])] if self.mid in d]
        return self.xy(np.median(np.array(pts), axis=0)) if pts else None

    def model(self):
        if len(self.samples) < 3:
            return None
        S = np.float64([s for s, _ in self.samples])
        sv = np.linalg.svd(S - S.mean(0), compute_uv=False)
        if sv[-1] / math.sqrt(len(S)) < 20:            # needs moves in both X and Y first
            return None
        X = np.column_stack([S, np.ones(len(S))])
        M, *_ = np.linalg.lstsq(X, np.float64([p for _, p in self.samples]), rcond=None)
        return M

    def predict(self, steps):
        M = self.model()
        return None if M is None else np.array([steps[0], steps[1], 1.0]) @ M

    def check(self, cur, tgt):
        """Raises Fenced if the move cur -> tgt (steps) would take ID 6 off the board."""
        p_t = self.predict(tgt)
        if p_t is None or self.dist(p_t) >= 0:
            return
        p_c = self.last[1] if self.last and tuple(self.last[0]) == tuple(cur) else self.predict(cur)
        if p_c is not None and self.dist(p_t) > self.dist(p_c) + 1:   # outside, but heading in
            return
        raise Fenced(f"ID 6 would end {-self.dist(p_t):.0f} mm outside the board markers")

    def after(self, steps):
        xy = self.where()
        if xy is not None:
            self.samples.append((tuple(int(v) for v in steps), xy))
            self.last = (tuple(int(v) for v in steps), xy)
        return xy

    def live(self, pts, stop):
        """Called with each live sighting while the machine moves."""
        if not self.moving or not self.inside_at_start or self.tripped:
            return
        xy = self.xy(pts)
        if xy is not None and self.dist(xy) < -self.live_tol:
            stop()
            self.tripped = True
            print(f"  FENCE: ID 6 crossed the board markers ({-self.dist(xy):.0f} mm out) - stopped")


# ================================================================ markers

def make_detector():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 4
    p.errorCorrectionRate = 0.4
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p)


def detect(det, frame, ids=None):
    """{id: 4 x 2 corners} of plausible markers (seen at an angle is fine here)."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, found, _ = det.detectMarkers(gray)
    out = {}
    for mid, c in zip([] if found is None else found.flatten(), corners):
        mid = int(mid)
        if ids is not None and mid not in ids:
            continue
        pts = c.reshape(4, 2).astype(np.float64)
        sides = [np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]
        if min(sides) < 8 or max(sides) / max(min(sides), 1e-6) > 4:
            continue
        if mid in out:                       # the same ID twice: ambiguous, ignore it
            out[mid] = None
            continue
        out[mid] = pts
    return {k: v for k, v in out.items() if v is not None}


def centre(pts):
    """Projected centre of a square = where its diagonals cross (exact under perspective)."""
    p0, p1, p2, p3 = pts
    d1, d2 = p2 - p0, p3 - p1
    A = np.array([d1, -d2]).T
    try:
        s, _ = np.linalg.solve(A, p1 - p0)
    except np.linalg.LinAlgError:
        return pts.mean(0)
    return p0 + s * d1


def measure(cam, det, ids, n, settle, ui, size_mm, intr, mat):
    """Median marker corners over n frames taken after the machine settled."""
    t0 = time.time() + settle
    while time.time() < t0:
        ui()
        time.sleep(0.02)
    frames = cam.frames_after(t0, n, timeout=3 + n * 0.5)
    seen = {i: [] for i in ids}
    for f in frames:
        for mid, pts in detect(det, f, ids).items():
            seen[mid].append(pts)
    out = {}
    for mid, lst in seen.items():
        if len(lst) < max(2, len(frames) // 2):
            continue
        pts = np.median(np.array(lst), axis=0)
        cs = np.array([centre(p) for p in lst])
        pz = AP.marker_pose(pts, size_mm, intr, mat)
        out[mid] = {"pts": pts, "uv": centre(pts), "jitter": float(np.linalg.norm(cs.std(0))),
                    "frames": len(lst), "h_pose": pz["height"] if pz else None,
                    "xy_pose": pz["mat_xy"] if pz else None}
    return out


# ================================================================ geometry

def ray_to_height(uv, h, intr, mat):
    """Point on the plane `h` mm above the mat seen at pixel uv (mat mm)."""
    Rm, tm = mat
    C = -Rm.T @ tm
    if np.any(intr.dist):
        n = cv2.undistortPoints(np.float64(uv).reshape(1, 1, 2), intr.K, intr.dist).reshape(2)
        ray = np.array([n[0], n[1], 1.0])
    else:
        ray = np.linalg.inv(intr.K) @ np.array([uv[0], uv[1], 1.0])
    d = Rm.T @ ray
    t = (-h - C[2]) / d[2]
    return (C + t * d)[:2]


def project(P, intr, mat):
    Rm, tm = mat
    rvec, _ = cv2.Rodrigues(Rm)
    return cv2.projectPoints(np.float64(P).reshape(-1, 3), rvec, tm, intr.K, intr.dist)[0].reshape(-1, 2)


def fit(obs, ids, intr, mat):
    """obs: list of (marker id, steps (x, y), pixel centre uv, height from the marker's pose).
    Model: marker m sits at A s + b_m, h_m mm above the mat. Least squares in pixels,
    plus a weak pull of h_m towards the marker's own pose estimate."""
    ids = [i for i in ids if any(o[0] == i for o in obs)]
    S = np.array([o[1] for o in obs], np.float64)
    s_mean = S.mean(0)
    Sn = (S - s_mean) / 1000.0
    UV = np.array([o[2] for o in obs])
    mi = np.array([ids.index(o[0]) for o in obs])
    h_prior = np.array([np.median([o[3] for o in obs if o[0] == i and o[3] is not None] or [0.0]) for i in ids])

    # start: straight line through the markers' own pose positions
    X0 = np.array([ray_to_height(o[2], h_prior[ids.index(o[0])], intr, mat) for o in obs])
    M = np.c_[Sn, np.eye(len(ids))[mi]]
    sol_x, *_ = np.linalg.lstsq(M, X0[:, 0], rcond=None)
    sol_y, *_ = np.linalg.lstsq(M, X0[:, 1], rcond=None)
    A0 = np.array([sol_x[:2], sol_y[:2]])
    p0 = list(A0.ravel())
    for k in range(len(ids)):
        p0 += [sol_x[2 + k], sol_y[2 + k], h_prior[k]]

    def unpack(p):
        A = np.array(p[:4]).reshape(2, 2)
        B = np.array(p[4:]).reshape(len(ids), 3)
        return A, B

    def residuals(p):
        A, B = unpack(p)
        XY = Sn @ A.T + B[mi, :2]
        P = np.c_[XY, -B[mi, 2]]
        r = ((project(P, intr, mat) - UV) / SIGMA_PX).ravel()
        return np.r_[r, (B[:, 2] - h_prior) / SIGMA_H]

    res = least_squares(residuals, np.array(p0), method="lm")
    A, B = unpack(res.x)
    # parameter uncertainty from the fit's own scatter
    dof = max(1, len(res.fun) - len(res.x))
    s2 = float(res.fun @ res.fun) / dof
    try:
        cov = np.linalg.inv(res.jac.T @ res.jac) * s2
    except np.linalg.LinAlgError:
        cov = np.full((len(res.x), len(res.x)), np.nan)
    A_step = A / 1000.0                                   # mm per step
    # residuals in mm on the marker's plane
    mm_res = []
    for k, o in enumerate(obs):
        m = mi[k]
        model = Sn[k] @ A.T + B[m, :2]
        seen = ray_to_height(o[2], B[m, 2], intr, mat)
        mm_res.append(seen - model)
    return {"A": A_step, "s_mean": s_mean, "ids": ids, "b": {i: B[k, :2] for k, i in enumerate(ids)},
            "h": {i: float(B[k, 2]) for k, i in enumerate(ids)}, "cov": cov, "mm_res": np.array(mm_res),
            "px_rms": float(np.sqrt(np.mean((res.fun[:2 * len(obs)] * SIGMA_PX) ** 2)))}


def model_xy(F, s, mid):
    return F["A"] @ (np.float64(s) - F["s_mean"]) + F["b"][mid]


def axis_report(F):
    A = F["A"]
    ax, ay = A[:, 0], A[:, 1]
    spm = 1 / np.linalg.norm(ax), 1 / np.linalg.norm(ay)
    # uncertainty of steps/mm from the covariance of A (first 4 params, scaled by 1/1000)
    cov = F["cov"][:4, :4] / 1e6
    def spm_sd(col):
        v = A[:, col]
        g = np.zeros(4)
        g[[col, 2 + col]] = -v / np.linalg.norm(v) ** 3
        return float(math.sqrt(max(0.0, g @ cov @ g)))
    ang_x = math.degrees(math.atan2(ax[1], ax[0]))
    ang_y = math.degrees(math.atan2(ay[1], ay[0]))
    between = math.degrees(math.acos(np.clip(abs(ax @ ay) / (np.linalg.norm(ax) * np.linalg.norm(ay)), 0, 1)))
    return {"spm": spm, "spm_sd": (spm_sd(0), spm_sd(1)), "dir_x": ang_x, "dir_y": ang_y,
            "between": between, "mirrored": float(np.linalg.det(A)) < 0}


# ================================================================ board orientation

def square_centre(name, rot):
    f, r = FILES.index(name[0]), int(name[1]) - 1
    c, rw = square_to_cell(f, r, rot)
    return np.array([(c + 0.5) * CELL, (rw + 0.5) * CELL])


def guess_rotation(frame, corners, dark_corners):
    """Of the two a1 corners the square colours allow, the one with the white pieces
    nearer (start position: ranks 1-2 brighter than 7-8). Returns (rot, confidence)."""
    cands = rotations_for(dark_corners)
    dst = np.float32([[0, 0], [600, 0], [600, 400], [0, 400]])
    warp = cv2.warpPerspective(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY),
                               cv2.getPerspectiveTransform(np.float32(corners), dst), (600, 400))
    scores = {}
    for rot in cands:
        def band(ranks):
            vals = []
            for f in range(8):
                for r in ranks:
                    c, rw = square_to_cell(f, r, rot)
                    vals.append(warp[rw * 50 + 10:rw * 50 + 40, c * 50 + 10:c * 50 + 40].mean())
            return float(np.mean(vals))
        scores[rot] = band((0, 1)) - band((6, 7))
    best = max(scores, key=scores.get)
    return best, abs(scores[cands[0]] - scores[cands[1]])


# ================================================================ drawing

def draw(frame, lines, intr=None, mat=None, corners=None, marks=(), live=None, target=None):
    k = min(1.0, 1280 / frame.shape[1])
    img = cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    if corners is not None:
        cv2.polylines(img, [np.int32(np.float64(corners) * k)], True, (0, 200, 255), 2, cv2.LINE_AA)
    for (uv, col) in marks:
        cv2.circle(img, (int(uv[0] * k), int(uv[1] * k)), 4, col, -1, cv2.LINE_AA)
    if live:
        for mid, pts in live.items():
            cv2.polylines(img, [np.int32(pts * k)], True, (0, 255, 0), 2, cv2.LINE_AA)
            c = centre(pts) * k
            cv2.putText(img, str(mid), (int(c[0]) + 8, int(c[1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    if target is not None and intr is not None:
        uv = project(np.array([[target[0], target[1], 0.0]]), intr, mat)[0] * k
        cv2.drawMarker(img, (int(uv[0]), int(uv[1])), (255, 0, 255), cv2.MARKER_CROSS, 28, 2)
    bar = np.full((24 * len(lines) + 12, img.shape[1], 3), (32, 30, 28), np.uint8)
    for i, t in enumerate(lines):
        cv2.putText(bar, t, (10, 26 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
    return np.vstack([img, bar])


# ================================================================ main procedure

def run(args, cam=None, link=None):
    cam = cam or Camera(args.camera, args.width, args.height)
    det = make_detector()
    gripper_ids = args.ids
    window = not args.no_window
    if window:
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    state = {"lines": ["starting"], "marks": [], "corners": None, "intr": None, "mat": None,
             "target": None, "live": False, "key": -1}
    last_draw = [0.0]
    link_box = [None]
    tkeys = TermKeys() if window else None
    state["tkeys"] = tkeys

    def ui(force=False):
        if not window:
            return
        now = time.time()
        if not force and now - last_draw[0] < 0.08:
            return
        last_draw[0] = now
        f = cam.latest()
        live = detect(det, f, gripper_ids) if state["live"] else None
        fence = state.get("fence")
        if fence and live and fence.mid in live:
            fence.live(live[fence.mid], lambda: link_box[0].send("stop\n"))
        cv2.imshow(WIN, draw(f, state["lines"], state["intr"], state["mat"], state["corners"],
                             state["marks"], live, state["target"]))
        ov = getattr(cam, "overview", None)           # the simulator's 3D view (--sim)
        if ov is not None:
            cv2.imshow(SIM_WIN, ov)
            if not state.get("sim_mouse"):
                cv2.setMouseCallback(SIM_WIN, cam.on_mouse)
                state["sim_mouse"] = True
        key = cv2.waitKey(1) & 0xFF
        if key == 255 and tkeys:
            key = tkeys.get()
        if key != 255 and ov is not None and cam.on_key(key):
            key = 255
        if key in (ord("q"), 27) and not state.get("touch"):
            raise Abort()
        if key != 255:
            state["key"] = key

    def say(*lines):
        state["lines"] = list(lines)
        print(" | ".join(lines))
        ui(force=True)

    # ---- 1. the mat
    frame = cam.latest()
    H, W = frame.shape[:2]
    say(f"camera {W} x {H}: looking for the board ...")
    r = None
    for _ in range(40):
        frame = cam.latest()
        k = min(1.0, 1200 / W)
        r = find_board(cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA))
        if r["ok"]:
            break
        ui()
        time.sleep(0.2)
    if not r or not r["ok"]:
        os.makedirs("vision_snapshots", exist_ok=True)
        path = f"vision_snapshots/{time.strftime('%Y%m%d-%H%M%S')}_gantry_noboard.png"
        cv2.imwrite(path, frame)
        raise SystemExit(f"Board not found: {r['message'] if r else ''}  (picture saved: {path})")
    corners = np.float64(r["corners"]) / k
    intr = AP.Intrinsics(W, H)
    if args.calib:
        intr = AP.Intrinsics(W, H, calib=args.calib)
    else:
        f_est, why = AP.focal_from_rectangle(corners, W, H, (AP.MAT_COLS * CELL, AP.MAT_ROWS * CELL))
        if f_est is None:
            raise SystemExit(f"Can't get the focal length from the mat ({why}): pass --calib")
        intr.K = np.array([[f_est, 0, W / 2], [0, f_est, H / 2], [0, 0, 1]])
        intr.source = f"from mat: f {f_est:.0f} px"
    mat = AP.mat_pose(corners, intr)
    Rm, tm = mat
    cam_c = -Rm.T @ tm
    state.update(corners=corners, intr=intr, mat=mat)
    saved = load_fingers() if args.rotation is None and not args.touch_off else None
    if args.rotation is None and saved and saved.get("rotation") is not None:
        rot, rot_note = int(saved["rotation"]), f"from {FINGERS_FILE}"
    elif args.rotation is None:
        rot, conf = guess_rotation(frame, corners, r["dark_corners"])
        rot_note = f"guessed from the pieces (confidence {conf:.0f}{', LOW' if conf < 15 else ''})"
    else:
        rot, rot_note = args.rotation, "given"
    print(f"Board found. Camera {-cam_c[2]:.0f} mm above the mat; intrinsics {intr.source}.")
    print(f"a1 corner: rotation {rot} ({rot_note}).")

    # corner markers on the mat (for registering the mat from the markers later)
    board_markers = {}
    bm_start = detect(det, frame, args.board_ids)
    for mid, pts in bm_start.items():
        pz = AP.marker_pose(pts, args.board_size, intr, mat)
        if pz:
            board_markers[mid] = {"xy": [round(float(v), 1) for v in pz["mat_xy"]], "height": round(pz["height"], 1)}
    # the corner markers sit just outside the grid's corners: if a grid corner has none near it,
    # the grid was put on the wrong side of the board (capture area mistaken) and every
    # measurement would be warped
    if len(bm_start) >= 3:
        mk_xy = [ray_to_height(centre(p), 0.0, intr, mat) for p in bm_start.values()]
        far = [c for c in ((0, 0), (AP.MAT_COLS * CELL, 0), (AP.MAT_COLS * CELL, AP.MAT_ROWS * CELL), (0, AP.MAT_ROWS * CELL))
               if min(np.linalg.norm(np.float64(c) - q) for q in mk_xy) > 1.5 * CELL]
        known = {i: BOARD_MARKER_XY[i] for i in bm_start if i in BOARD_MARKER_XY}
        if len(far) > 4 - len(bm_start) and len(known) == 4:
            # rebuild the mat from the four corner markers instead (their places on the mat are known)
            obj = np.float64([[*BOARD_MARKER_XY[i], 0.0] for i in known])
            img = np.float64([centre(bm_start[i]) for i in known])
            ok, rv, tv = cv2.solvePnP(obj, img, intr.K, intr.dist, flags=cv2.SOLVEPNP_IPPE)
            if ok:
                R_, _ = cv2.Rodrigues(rv)
                mat = (R_, tv.ravel())
                grid = np.float64([[0, 0, 0], [AP.MAT_COLS * CELL, 0, 0],
                                   [AP.MAT_COLS * CELL, AP.MAT_ROWS * CELL, 0], [0, AP.MAT_ROWS * CELL, 0]])
                corners = project(grid, intr, mat)
                Rm, tm = mat
                cam_c = -Rm.T @ tm
                state.update(corners=corners, mat=mat)
                far = []
                print("The grid finder put the capture area on the wrong side; the mat is taken from the "
                      f"corner markers instead (camera {-cam_c[2]:.0f} mm above the mat).")
                if rot_note.startswith("guessed"):
                    raise SystemExit("The a1 corner was guessed from that wrong grid: run again with --rotation N.")
                for mid, pts in bm_start.items():
                    pz = AP.marker_pose(pts, args.board_size, intr, mat)
                    if pz:
                        board_markers[mid] = {"xy": [round(float(v), 1) for v in pz["mat_xy"]],
                                              "height": round(pz["height"], 1)}
        if len(far) > 4 - len(bm_start):
            os.makedirs("vision_snapshots", exist_ok=True)
            path = f"vision_snapshots/{time.strftime('%Y%m%d-%H%M%S')}_gantry_badgrid.png"
            cv2.imwrite(path, frame)
            raise SystemExit(f"The 12 x 8 grid found doesn't line up with the corner markers (grid corners {far} mm "
                             f"have none near them): the capture area was probably taken for the wrong side. "
                             f"{r['message']}  Light the mat evenly and run again (picture saved: {path}).")

    # ---- 2. the machine
    if link is None:
        if args.server:
            link = RemoteGantry(args.server)
        else:
            link = GantryLink(port=args.port)
            if link.sim is not None:
                raise SystemExit("No Arduino found on this computer's USB. Plug it in, give --port, "
                                 "or use --server http://<pi-address>:8080 if it is on the Pi.")
    _LINK[0] = link
    link_box[0] = link
    m = Machine(link, ui)
    m.fence = None
    if not args.no_fence:
        seen_ids = [i for i in args.board_ids if i in bm_start]
        if len(seen_ids) < len(args.board_ids) - 1 or len(seen_ids) < 3:
            raise SystemExit(f"Only corner markers {seen_ids} are in view: the fence needs at least 3 of "
                             f"{args.board_ids}. Uncover them (or --no-fence, not recommended).")
        poly = [ray_to_height(centre(bm_start[i]), 0.0, intr, mat) for i in seen_ids]
        if len(poly) == 3:
            # the markers form a rectangle: the corner with the right angle is opposite the missing one
            def corner_cos(k):
                a, b = poly[(k + 1) % 3] - poly[k], poly[(k + 2) % 3] - poly[k]
                return abs(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b))
            k = min(range(3), key=corner_cos)
            missing = [i for i in args.board_ids if i not in seen_ids][0]
            guess = poly[(k + 1) % 3] + poly[(k + 2) % 3] - poly[k]
            print(f"Corner marker {missing} not seen: placed at {np.round(guess).astype(int).tolist()} mm "
                  f"from the other three (rectangle)")
            poly.append(guess)
        m.fence = Fence(poly, intr, mat, cam, det, args.fence_id, args.size, margin=args.fence_margin)
        state["fence"] = m.fence
        state["live"] = True
        print(f"Fence: ID {args.fence_id} stays inside the corner markers {args.board_ids} "
              f"(polygon {np.round(m.fence.poly).astype(int).tolist()} mm on the mat)")
    m.hello()
    if m.alarm or m.st["state"] == "ALARM":
        if not args.home:
            raise SystemExit("The controller is in ALARM: send 'unlock' / home it, then run again.")
        print(f"Controller in ALARM ({m.alarm or 'reason not seen'}): unlocking, homing clears it ...")
        m.link.send("unlock\n")
        end = time.time() + 3.0
        while (m.alarm or m.st["state"] == "ALARM") and time.time() < end:
            m.link.send("?\n")
            time.sleep(0.2)
            m.pump()
        if m.alarm or m.st["state"] == "ALARM":
            raise SystemExit(f"The controller stays in ALARM after unlock ({m.alarm}): check the limit switches / estop.")
    if args.home:
        say("homing ...")
        m.home()
    elif m.st["homed"] & 3 != 3:
        raise SystemExit("X and Y are not homed: run again without --no-home.")
    pos0 = list(m.st["pos"])
    print(f"Controller at {pos0}, soft limits X {m.cfg.get('X', {}).get('travel')} Y {m.cfg.get('Y', {}).get('travel')}")

    # sweep range: --x/--y, else drive to two opposite corners of the board and press Enter
    travel = {n: m.cfg.get(n, {}).get("travel", 0) for n in "XY"}
    picked = None
    if not (args.x and args.y) and (travel["X"] <= 0 or travel["Y"] <= 0 or m.fence):
        if not window and not m.fence:
            raise SystemExit("No window: give the sweep range with --x MIN MAX --y MIN MAX (steps).")
        if m.fence and not args.manual_range:
            picked = auto_range(m, travel, say, margin=args.auto_margin)
        else:
            picked = pick_range(m, state, ui, say)
        if picked is None:
            raise SystemExit("No sweep range picked.")

    def axis_range(given, name, i):
        if given:
            return list(given)
        if picked is not None:
            return sorted([int(picked[0][i]), int(picked[1][i])])
        return [int(travel[name] * 0.08), int(travel[name] * 0.92)]
    xr, yr = axis_range(args.x, "X", 0), axis_range(args.y, "Y", 1)
    ov = args.overshoot
    xr[0], yr[0] = max(xr[0], ov), max(yr[0], ov)
    gx = np.linspace(xr[0], xr[1], args.grid[0]).round().astype(int)
    gy = np.linspace(yr[0], yr[1], args.grid[1]).round().astype(int)
    points = []
    for j, y in enumerate(gy):
        row = [(int(x), int(y)) for x in gx]
        points += row if j % 2 == 0 else row[::-1]
    mid_pt = (int(gx[len(gx) // 2]), int(gy[len(gy) // 2]))
    if m.fence and m.fence.model() is not None:
        keep = [p for p in points if m.fence.dist(m.fence.predict(p)) >= 5]
        if len(keep) < len(points):
            print(f"Fence: {len(points) - len(keep)} of {len(points)} sweep points would put ID 6 off the board - left out")
        points = keep
        if not points:
            raise SystemExit("Every sweep point is outside the board markers: pick the corners again.")
        mid_pt = max(points, key=lambda p: m.fence.dist(m.fence.predict(p)))
    print(f"Sweep: X {xr[0]}..{xr[1]}, Y {yr[0]}..{yr[1]} steps, {len(points)} points, "
          f"approach from below by {ov} steps, {args.frames} frames each.")

    def go(x, y, frm=(-1, -1)):
        """Move to (x, y), arriving from the side given by frm (-1 = from lower steps)."""
        m.move(x + frm[0] * ov, y + frm[1] * ov)
        return m.move(x, y)

    def look(label):
        meas = measure(cam, det, gripper_ids, args.frames, args.settle, ui, args.size, intr, mat)
        if not meas:
            print(f"  {label}: gripper markers not seen - skipped")
        return meas

    # Highest reachable steps per axis, learned when a sweep move runs into a + limit
    # switch (no soft limit set, or the camera's range reaches past the real travel).
    cap = [None, None]

    def reachable(p):
        return all(c is None or v <= c for v, c in zip(p, cap))

    def limit_axis(e):
        """Axis index (0 X, 1 Y) if e is a + limit-switch alarm, else None."""
        s = str(e)
        for i, n in enumerate("XY"):
            if f"limit {n}+" in s:
                return i
        return None

    def recover_from_limit(i):
        """After a + limit alarm: note where the axis stopped, clear the alarm, home again."""
        end = time.time() + 1.0
        while time.time() < end:                  # the status line with the stop position
            m.pump()
            time.sleep(0.05)
        stopped = int(m.st["pos"][i])
        cap[i] = stopped - LIMIT_BACKOFF
        n = "XY"[i]
        print(f"  {n} hit its + limit switch at about {stopped} steps: sweeping only up to {cap[i]} on {n}")
        m.link.send("unlock\n")
        end = time.time() + 3.0
        while m.alarm and time.time() < end:
            m.link.send("?\n")
            time.sleep(0.2)
            m.pump()
        if m.alarm:
            raise GantryError(f"alarm still active after unlock: {m.alarm}")
        say(f"re-homing after the {n}+ limit switch ...")
        m.home()

    state["live"] = True
    obs, records = [], []
    try:
        # ---- 3. sweep
        say("repeatability: first visit of the middle point")
        go(*mid_pt)
        rep_a = look("middle (start)")
        for i, (x, y) in enumerate(points):
            if not reachable((x, y)):
                print(f"  point {i + 1}: x {x} y {y}: skipped (past the limit switch)")
                continue
            say(f"sweep point {i + 1} / {len(points)}: x {x} y {y}", "q = stop")
            try:
                go(x, y)
            except Fenced as e:
                print(f"  point {i + 1}: x {x} y {y}: skipped ({e})")
                continue
            except GantryError as e:
                ax_i = limit_axis(e)
                if ax_i is None:
                    raise
                recover_from_limit(ax_i)
                print(f"  point {i + 1}: x {x} y {y}: skipped (limit switch)")
                continue
            meas = look(f"point {i + 1}")
            for mid, d in meas.items():
                obs.append((mid, (x, y), d["uv"], d["h_pose"]))
                state["marks"].append((d["uv"], (255, 200, 0)))
            records.append({"steps": [x, y], "seen": sorted(meas), "jitter_px": {k: round(v["jitter"], 3) for k, v in meas.items()}})
            print(f"  point {i + 1}: x {x} y {y}: markers {sorted(meas)}"
                  + "".join(f"  [{k}] jitter {v['jitter']:.2f}px" for k, v in meas.items()))
        points = [p for p in points if reachable(p)]
        # ---- 4. backlash: the same points approached from the other side, one axis at a time
        corners_in = [p for p in points if p[0] in (gx[0], gx[-1]) or p[1] in (gy[0], gy[-1])]
        bl_pts = [mid_pt] + ([min(corners_in, key=lambda p: p[0] - p[1]), max(corners_in, key=lambda p: p[0] - p[1])]
                             if corners_in else [])
        bl = {"x": [], "y": []}
        for (x, y) in bl_pts:
            for ax, frm in (("x", (1, -1)), ("y", (-1, 1))):
                pre = (x + frm[0] * ov, y + frm[1] * ov)
                trav = [m.cfg.get(a_, {}).get("travel", 0) for a_ in "XY"]
                if not reachable(pre) or any(v < 0 or (t > 0 and v > t) for v, t in zip(pre, trav)):
                    print(f"  backlash {ax} at {x} {y}: skipped (no room to arrive from above: at the end of travel)")
                    continue
                say(f"backlash {ax.upper()}: x {x} y {y}, arriving from above")
                try:
                    go(x, y, frm)
                except Fenced as e:
                    print(f"  backlash {ax} at {x} {y}: skipped ({e})")
                    continue
                bl[ax].append(((x, y), look(f"backlash {ax}")))
        say("repeatability: middle point again")
        go(*mid_pt)
        rep_b = look("middle (end)")
    except (Abort, KeyboardInterrupt):
        m.stop()
        raise SystemExit("Stopped.")
    except GantryError as e:
        m.stop()
        raise SystemExit(f"Machine error: {e}")

    if len({o[1] for o in obs}) < 6:
        raise SystemExit(f"Only {len({o[1] for o in obs})} positions had the markers in view: too few to fit.")

    # ---- 5. fit
    F = fit(obs, gripper_ids, intr, mat)
    rep = axis_report(F)
    res_mm = np.linalg.norm(F["mm_res"], axis=1)
    ux = F["A"][:, 0] / np.linalg.norm(F["A"][:, 0])
    uy = F["A"][:, 1] / np.linalg.norm(F["A"][:, 1])

    def backlash(ax, u):
        vals = []
        for (s, meas) in bl[ax]:
            for mid, d in meas.items():
                if mid in F["h"]:
                    seen = ray_to_height(d["uv"], F["h"][mid], intr, mat)
                    vals.append(float((seen - model_xy(F, s, mid)) @ u))
        return float(np.median(vals)) if vals else None
    bl_x, bl_y = backlash("x", ux), backlash("y", uy)
    repeat = [float(np.linalg.norm(ray_to_height(rep_a[i]["uv"], F["h"][i], intr, mat)
                                   - ray_to_height(rep_b[i]["uv"], F["h"][i], intr, mat)))
              for i in F["h"] if i in rep_a and i in rep_b]
    # did the camera move? the corner markers are fixed to the table
    bm_end = detect(det, cam.latest(), args.board_ids)
    common = [i for i in bm_start if i in bm_end]
    cam_shift = max(float(np.abs(bm_end[i] - bm_start[i]).max()) for i in common) if common else None

    L = []
    L.append(f"Gantry calibration {time.strftime('%Y-%m-%d %H:%M')}: {len({o[1] for o in obs})} positions, "
             f"{len(obs)} marker sightings (markers {F['ids']})")
    L.append(f"  steps / mm   X {rep['spm'][0]:.2f}  Y {rep['spm'][1]:.2f}  (camera only: the overall scale is good to"
             f" ~1 % - set by the marker size; the two-square touch-off makes it exact)")
    L.append(f"  angle between X and Y: {rep['between']:.2f} deg  (squareness error {90 - rep['between']:+.2f} deg"
             f" = {math.tan(math.radians(90 - rep['between'])) * 400:.1f} mm over 400 mm)")
    L.append(f"  machine +X points {rep['dir_x']:.1f} deg, +Y {rep['dir_y']:.1f} deg from the mat's columns axis"
             + (" (axes form a mirrored pair)" if rep["mirrored"] else ""))
    L.append(f"  straight-line fit: {np.sqrt(np.mean(res_mm ** 2)):.2f} mm RMS, worst {res_mm.max():.2f} mm "
             f"({F['px_rms']:.2f} px)")
    L.append(f"  backlash: X {'-' if bl_x is None else f'{bl_x:.2f} mm'}   Y {'-' if bl_y is None else f'{bl_y:.2f} mm'}")
    L.append(f"  repeatability (same point, start vs end): {max(repeat):.2f} mm" if repeat else "  repeatability: not measured")
    L.append(f"  marker heights above the mat: " + ", ".join(f"ID {i} {h:.0f} mm" for i, h in F["h"].items()))
    if cam_shift is not None:
        L.append(f"  camera moved by {cam_shift:.1f} px during the run (corner markers)"
                 + ("  <- results unreliable, fix the camera mount" if cam_shift > 1.5 else ""))
    worst = np.argsort(res_mm)[::-1][:3]
    L.append("  largest misfits: " + ", ".join(f"{obs[i][1]} id {obs[i][0]}: {res_mm[i]:.2f} mm" for i in worst))
    for i, n in enumerate("XY"):
        if cap[i] is not None:
            L.append(f"  {n} ran into its + limit switch near {cap[i] + LIMIT_BACKOFF} steps: set {n}'s Max travel "
                     f"(dashboard, then Write / Save to EEPROM) to about {cap[i]} so soft limits stop it first")
    print("\n" + "\n".join(L) + "\n")

    result = {
        "date": time.strftime("%Y-%m-%d %H:%M"), "camera": [W, H], "intrinsics": intr.source,
        "mat_corners_px": corners.round(2).tolist(), "rotation": rot,
        "mm_per_step": F["A"].tolist(), "steps_mean": F["s_mean"].tolist(),
        "marker_xy_at_mean": {str(i): v.tolist() for i, v in F["b"].items()},
        "marker_height": {str(i): v for i, v in F["h"].items()},
        "steps_per_mm": list(rep["spm"]), "steps_per_mm_sd": list(rep["spm_sd"]),
        "axis_angle_deg": rep["between"], "x_dir_deg": rep["dir_x"], "y_dir_deg": rep["dir_y"],
        "fit_rms_mm": float(np.sqrt(np.mean(res_mm ** 2))), "fit_max_mm": float(res_mm.max()),
        "backlash_mm": {"x": bl_x, "y": bl_y}, "repeatability_mm": max(repeat) if repeat else None,
        "camera_shift_px": cam_shift, "points": records, "limit_caps": cap, "board_markers": board_markers,
        "board_marker_size_mm": args.board_size, "gripper_marker_size_mm": args.size,
    }

    # ---- 6. touch-off: fingers on known squares
    touches = []
    z_start = int(m.st["pos"][2])
    state["touch_z"] = None
    touch_z = []
    fingers = None if (args.touch_off or args.no_touch) else load_fingers()
    fmid = fingers and fingers.get("marker")
    if fingers and fmid in F["b"]:
        # automatic: the camera's model + where the fingers sit on the gripper. The scale comes
        # from the last hand touch-off (exact over a1-h8), or the pulley maths (6.25 steps/mm).
        spm_use = np.float64(fingers.get("steps_per_mm") or [args.spm, args.spm])
        A_use = F["A"] / np.linalg.norm(F["A"], axis=0) / spm_use
        off = np.float64(fingers["offset_mm"])
        print(f"\nAutomatic touch-off: fingers {off.tolist()} mm from marker {fmid} ({FINGERS_FILE}, {fingers['date']}), "
              f"scale {spm_use.round(3).tolist()} steps/mm")
        for sq in args.touch:
            t = F["s_mean"] + np.linalg.inv(A_use) @ (square_centre(sq, rot) - off - F["b"][fmid])
            touches.append((sq, (int(round(t[0])), int(round(t[1])))))
            touch_z.append(fingers.get("zPick"))
            print(f"  {sq}: steps {touches[-1][1]}")
    elif not args.no_touch and (window or getattr(args, "sim_touch", None)):
        Ainv = np.linalg.inv(F["A"])
        for sq in args.touch:
            if touches:            # start from the previous touch: already close
                s_guess = np.float64(touches[0][1]) + Ainv @ (square_centre(sq, rot) - square_centre(touches[0][0], rot))
            else:                  # the marker over the square: the fingers are near it
                s_guess = F["s_mean"] + Ainv @ (square_centre(sq, rot) - F["b"][F["ids"][0]])
            t = (args.sim_touch(m, sq, rot, state) if getattr(args, "sim_touch", None)
                 else touch_off(m, sq, s_guess, F, rot, state, ui, say))
            if t is None:
                break
            touches.append((sq, t))
            touch_z.append(state["touch_z"])
            print(f"Touch-off {sq}: steps {t}")
    A_final, scale_note = F["A"], "camera only (+-1 %)"
    if len(touches) >= 2:
        (q1, s1), (q2, s2) = touches[0], touches[1]
        d_mm = square_centre(q2, rot) - square_centre(q1, rot)
        d_cam = F["A"] @ (np.float64(s2) - np.float64(s1))
        c = np.linalg.norm(d_cam) / np.linalg.norm(d_mm)
        turn = math.degrees(math.atan2(d_cam[1], d_cam[0]) - math.atan2(d_mm[1], d_mm[0]))
        turn = (turn + 180) % 360 - 180
        A_final = F["A"] / c
        scale_note = f"from the {q1}-{q2} touch-off ({(c - 1) * 100:+.2f} % vs the camera alone)"
        print(f"  {q1} -> {q2}: the camera alone said {np.linalg.norm(d_cam):.1f} mm, the board says "
              f"{np.linalg.norm(d_mm):.1f} mm; direction agrees within {turn:+.2f} deg"
              + ("  <- large: check the touch-offs and the a1 corner (--rotation)" if abs(turn) > 0.5 else ""))
        result["touch_scale"] = c
    spm = 1 / np.linalg.norm(A_final, axis=0)
    result["steps_per_mm_final"] = spm.tolist()
    result["mm_per_step_final"] = A_final.tolist()
    print(f"\nSTEPS / MM: X {spm[0]:.2f}  Y {spm[1]:.2f}   ({scale_note})")
    print(f"  -> dashboard Settings > Steps / mm: X {spm[0]:.2f}  Y {spm[1]:.2f}")
    if touches and not fingers:
        fm = 6 if 6 in F["b"] else F["ids"][0]
        save_fingers(F, A_final, touches, touch_z, z_start, rot, fm)
    if touches:
        Fs = dict(F, A=A_final)
        game = board_steps(Fs, rot, touches[0][1], touches[0][0])
        result["touch"] = [{"square": q, "steps": list(t), "z": z} for (q, t), z in zip(touches, touch_z)]
        game["spm"] = [round(float(spm[0]), 4), round(float(spm[1]), 4)]
        zs = [z for z in touch_z if z is not None]
        if fingers and fingers.get("zPick") is not None:
            game["zPick"] = int(fingers["zPick"])
            print(f"  zPick {game['zPick']} (from {FINGERS_FILE})")
        elif zs and all(z != z_start for z in zs):        # the fingers were lowered onto the squares
            game["zPick"] = int(np.median(zs))
            print(f"  zPick {game['zPick']} (Z of the touch-offs; the sweep ran at Z {z_start})")
        else:
            print(f"  Z was not lowered in the touch-off: zPick left as it is")
        result["game"] = game
        print(f"  a1 {game['a1']}   h8 {game['h8']}   filesAlongY {game['filesAlongY']}")
        print(f"  per square: file step {game['fileVec']}, rank step {game['rankVec']}")
        print(f"  (the old straight-axis model would be off by up to {game['model_err_mm']:.1f} mm, on {game['model_err_sq']})")
        if len(touches) < 2:
            print("  only one touch-off: the square spacing rests on the camera scale (+-1 %, ~3 mm across the board)")
    with open(OUT_FILE, "w") as f:
        json.dump(result, f, indent=2, default=float)
    print(f"Saved {OUT_FILE}")
    if touches:
        if tkeys:
            tkeys.stop()
        game = result["game"]
        # ---- 7. X 0 on the line through corner markers 1 and 2: the firmware's X >= 0 soft
        #         limit then keeps the gripper from ever crossing it (games, dashboard, jogs)
        ys = [v[1] for v in game["squares"].values()] + list(yr)
        k = None if args.no_x_line else x_zero_at_line(dict(F, A=A_final), bm_start, args.x_line, args.fence_id,
                                                         [min(ys), max(ys)], intr, mat, args.x_line_margin)
        x_travel = m.cfg.get("X", {}).get("travel", 0)
        if k is not None and abs(k) <= args.x_line_tol:
            print(f"\nX limit: X 0 is already on the markers {args.x_line} line ({k:+d} steps): unchanged.")
            k = None
        if k is not None and k > 0 and x_travel > k:
            print(f"\nX limit: ID {args.fence_id} reaches the line through markers {args.x_line} at X {k}. "
                  f"Moving X 0 there (x travel {x_travel} -> {x_travel - k}); every position below shifts by -{k}.")
            for key in ("a1", "h8"):
                game[key] = [game[key][0] - k, game[key][1]]
            game["squares"] = {q: [v[0] - k, v[1]] for q, v in game["squares"].items()}
            game["x_shift"] = k
            game["x_travel_new"] = x_travel - k
        elif k is not None and k < 0:
            print(f"\nX limit: X 0 is {-k} steps on the board side of the markers {args.x_line} line: left as it is.")
        elif k is not None and x_travel <= 0:
            print(f"\nX limit: X has no travel set, so X 0 can't be moved to the markers {args.x_line} line "
                  f"(X {k}): run x_home_plus.py first.")
        elif k is not None:
            print(f"\nX limit: the line through markers {args.x_line} is at X {k}, at or below X 0: nothing to move.")
        else:
            print(f"\nX limit: couldn't place the line through markers {args.x_line} (not in view, or X runs along it).")
        with open(OUT_FILE, "w") as f:
            json.dump(result, f, indent=2, default=float)
        offer_save(args, game, link)
    cam.close()
    if window:
        cv2.destroyAllWindows()
    return result


def board_steps(F, rot, s0, sq):
    """Steps of every square's centre (fingers) from the fit + the touch-off point."""
    Ainv = np.linalg.inv(F["A"])
    c0 = square_centre(sq, rot)
    exact = {f"{f}{r}": np.float64(s0) + Ainv @ (square_centre(f"{f}{r}", rot) - c0)
             for f in FILES for r in range(1, 9)}
    a1, h8 = exact["a1"], exact["h8"]
    fvec = exact["b1"] - exact["a1"]
    along_y = abs(fvec[1]) > abs(fvec[0])
    dx, dy = (h8[0] - a1[0]) / 7, (h8[1] - a1[1]) / 7
    fv, rv = ((0, dy), (dx, 0)) if along_y else ((dx, 0), (0, dy))
    err, worst = 0.0, "a1"
    for name, e in exact.items():
        fi, ri = FILES.index(name[0]), int(name[1]) - 1
        model = a1 + fi * np.array(fv) + ri * np.array(rv)
        d = float(np.linalg.norm(F["A"] @ (model - e)))
        if d > err:
            err, worst = d, name
    fvec_exact = Ainv @ (square_centre("b1", rot) - square_centre("a1", rot))
    rvec_exact = Ainv @ (square_centre("a2", rot) - square_centre("a1", rot))
    a1i = np.round(a1)
    h8i = a1i + 7 * (fvec_exact + rvec_exact)            # consistent with the vectors (see arm_kinematics)
    return {"a1": [int(v) for v in a1i], "h8": [int(round(v)) for v in h8i], "filesAlongY": bool(along_y),
            "fileVec": [round(float(v), 2) for v in fvec_exact], "rankVec": [round(float(v), 2) for v in rvec_exact],
            "model_err_mm": err, "model_err_sq": worst,
            "squares": {k: [int(round(v)) for v in e] for k, e in exact.items()}}


LIMIT_BACKOFF = 100   # steps kept clear of a + limit switch the sweep ran into


def auto_range(m, travel, say, margin=50.0, max_hops=10):
    """Finds the board by itself: short guarded hops out of home (toward the middle of
    each axis) until the fence's model knows how X / Y steps move ID 6 on the mat, then
    maps the corner-marker polygon, shrunk by `margin` mm, into steps. Returns the two
    opposite corners (steps) of the area to sweep."""
    f = m.fence
    p0 = m.st["pos"][:2]
    dirs = []
    for i, n in enumerate("XY"):
        t = travel[n]
        dirs.append(-1 if t > 0 and p0[i] > t / 2 else 1)      # away from the switch it homed on
    hops = 0
    while f.model() is None or len(f.samples) < 4:
        if hops >= max_hops:
            raise SystemExit("Couldn't learn where the board is from the camera (ID 6 not seen while "
                             "leaving home?): check the view, or use --manual-range.")
        i = hops % 2
        p = m.st["pos"][:2]
        tgt = [p[0], p[1]]
        tgt[i] = max(0, p[i] + dirs[i] * Fence.HOP)
        say(f"finding the board: hop {hops + 1} ({'XY'[i]}{'+' if dirs[i] > 0 else '-'})")
        try:
            m.move(*tgt)
        except Fenced as e:
            print(f"  hop refused by the fence: {e}")
            dirs[i] = -dirs[i]
        hops += 1
    M = f.model()
    A, b = M[:2].T, M[2]                         # mat xy = A @ steps + b
    Ainv = np.linalg.inv(A)
    c = f.poly.mean(0)
    inner = [c + (q - c) * max(0.0, 1 - margin / np.linalg.norm(q - c)) for q in f.poly]
    S = np.array([Ainv @ (q - b) for q in inner])
    lo, hi = S.min(0), S.max(0)
    for i, n in enumerate("XY"):
        lo[i] = max(lo[i], 0)
        if travel[n] > 0:
            hi[i] = min(hi[i], travel[n])
    spm = 1 / np.linalg.norm(A, axis=0)
    print(f"  board found: sweep X {lo[0]:.0f}..{hi[0]:.0f}, Y {lo[1]:.0f}..{hi[1]:.0f} steps "
          f"(~{spm[0]:.2f} / {spm[1]:.2f} steps/mm from {len(f.samples)} camera points, {margin:.0f} mm inside the markers)")
    if hi[0] - lo[0] < 150 or hi[1] - lo[1] < 150:
        raise SystemExit("The board area in steps came out too small: check the camera view, or use --manual-range.")
    return (int(lo[0]), int(lo[1])), (int(hi[0]), int(hi[1]))


def pick_range(m, state, ui, say):
    """The user drives the gripper (raw X / Y) to two opposite corners of the area to sweep,
    over the board (the fence keeps ID 6 inside the corner markers). Returns both corners."""
    steps = {ord("1"): 6, ord("2"): 50, ord("3"): 250}          # ~1 / 8 / 40 mm at 6.25 steps/mm
    size = ord("2")
    corners = []
    state["touch"] = True
    try:
        while len(corners) < 2:
            p = m.st["pos"]
            which = "FIRST corner" if not corners else f"OPPOSITE corner (first was {list(corners[0])})"
            say(f"SWEEP RANGE: drive the gripper over the {which} of the board, markers in view.",
                f"d/a X+/-  w/s Y+/-  1/2/3 step ({steps[size]} steps)  - keys in this window or the terminal",
                f"pos {p}    Enter = use this corner    Esc = quit")
            state["key"] = -1
            while state["key"] == -1:
                ui(force=True)
                m.pump()
                time.sleep(0.03)
            key = state["key"]
            if key == 27:
                return None
            if key in (13, 10):
                p = tuple(int(v) for v in m.st["pos"][:2])
                f = getattr(m, "fence", None)
                if f is not None:
                    xy = f.last[1] if f.last and tuple(f.last[0]) == p else f.after(p)
                    if xy is None:
                        print("  ID 6 is not in view here: move until the camera sees it")
                        continue
                    if f.dist(xy) < 0:
                        print(f"  ID 6 is {-f.dist(xy):.0f} mm outside the board markers: drive onto the board")
                        continue
                if corners and (abs(p[0] - corners[0][0]) < 150 or abs(p[1] - corners[0][1]) < 150):
                    print(f"  {list(p)} is too close to the first corner in X or Y: go to the opposite corner")
                    continue
                corners.append(p)
                print(f"  corner {len(corners)}: X {p[0]} Y {p[1]}")
                continue
            if key in steps:
                size = key
                continue
            d = {ord("d"): (1, 0), ord("a"): (-1, 0), ord("w"): (0, 1), ord("s"): (0, -1)}.get(key)
            if d is None:
                continue
            try:
                m.move(max(0, p[0] + d[0] * steps[size]), max(0, p[1] + d[1] * steps[size]))
            except GantryError as e:
                print(f"  move refused: {e}")
                if m.alarm:
                    raise SystemExit(f"Controller alarm ({m.alarm}). Rerun: the script homes first.")
    finally:
        state["touch"] = False
    return corners


def touch_off(m, sq, s, F, rot, state, ui, say):
    """Move near the square, let the user centre the fingers with the keys."""
    Ainv = np.linalg.inv(F["A"])
    target = square_centre(sq, rot)
    state.update(target=target, touch=True)
    try:
        m.move(*s)
    except GantryError as e:
        print(f"Can't move to {sq}: {e}")
        return None
    steps_mm = {ord("1"): 0.5, ord("2"): 2.0, ord("3"): 10.0}
    z_steps = {ord("1"): 50, ord("2"): 200, ord("3"): 1000}
    size = ord("2")
    # board directions in mat mm
    up = square_centre(f"{sq[0]}{min(8, int(sq[1]) + 1)}", rot) - square_centre(f"{sq[0]}{max(1, int(sq[1]) - 1)}", rot)
    right = square_centre(f"h{sq[1]}", rot) - square_centre(f"a{sq[1]}", rot)
    up, right = up / np.linalg.norm(up), right / np.linalg.norm(right)
    while True:
        p = m.st["pos"]
        say(f"TOUCH-OFF on {sq}: centre the gripper fingers over {sq} (magenta cross)",
            f"w/s rank+/-  a/d file-/+  r/f Z up/down  1/2/3 step ({steps_mm[size]} mm, Z {z_steps[size]})",
            f"pos {p}    Enter = centred    Esc = skip")
        state["key"] = -1
        while state["key"] == -1:
            ui(force=True)
            m.pump()
            time.sleep(0.03)
        key = state["key"]
        if key == 27:
            state["touch"] = False
            return None
        if key in (13, 10):
            state["touch"] = False
            p = m.st["pos"]
            state["touch_z"] = int(p[2])
            print(f"  Z is now {p[2]}")
            return int(p[0]), int(p[1])
        if key in steps_mm:
            size = key
            continue
        d = {ord("w"): up, ord("s"): -up, ord("d"): right, ord("a"): -right}.get(key)
        try:
            if d is not None:
                ds = Ainv @ (d * steps_mm[size])
                m.move(p[0] + ds[0], p[1] + ds[1])
            elif key in (ord("r"), ord("f")):
                m.move(z=p[2] + (-1 if key == ord("r") else 1) * z_steps[size])
        except GantryError as e:
            print(f"  move refused: {e}")
            m.link.send("unlock\n") if m.alarm else None


FINGERS_FILE = "gripper_fingers.json"
SIM_WIN = "3D simulator"


def save_fingers(F, A, touches, touch_z, z_start, rot, mid):
    """After a hand touch-off: where the fingers sit relative to marker `mid` (mat mm),
    the exact steps / mm and the pick height, so later runs need no touch-off."""
    offs = [square_centre(q, rot) - (A @ (np.float64(t) - F["s_mean"]) + F["b"][mid]) for q, t in touches]
    zs = [z for z in touch_z if z is not None and z != z_start]
    d = {"date": time.strftime("%Y-%m-%d %H:%M"), "marker": mid, "rotation": rot,
         "offset_mm": [round(float(v), 2) for v in np.mean(offs, 0)],
         "offset_spread_mm": round(float(np.ptp(np.array(offs), 0).max()), 2) if len(offs) > 1 else None,
         "steps_per_mm": [round(float(v), 4) for v in 1 / np.linalg.norm(A, axis=0)] if len(touches) >= 2 else None,
         "zPick": int(np.median(zs)) if zs else None}
    with open(FINGERS_FILE, "w") as f:
        json.dump(d, f, indent=2)
    print(f"Saved {FINGERS_FILE}: fingers {d['offset_mm']} mm from marker {mid}"
          + (f" (the touch-offs agree within {d['offset_spread_mm']} mm)" if d["offset_spread_mm"] is not None else "")
          + " - later runs place a1 / h8 without a touch-off")
    return d


def load_fingers():
    """The saved finger data, or one rebuilt from the last run's hand touch-off."""
    try:
        with open(FINGERS_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        pass
    try:
        with open(OUT_FILE) as f:
            r = json.load(f)
        mid = "6" if "6" in r["marker_xy_at_mean"] else sorted(r["marker_xy_at_mean"])[0]
        F = {"s_mean": np.float64(r["steps_mean"]), "b": {int(mid): np.float64(r["marker_xy_at_mean"][mid])}}
        touches = [(t["square"], t["steps"]) for t in r["touch"]]
        zs = [t.get("z") for t in r["touch"]]
        z0 = None if all(z is not None for z in zs) and len(set(zs)) == 1 and r.get("game", {}).get("zPick") is None else -1
        print(f"Using the hand touch-off from {OUT_FILE} ({r['date']}) for the finger position")
        return save_fingers(F, np.float64(r["mm_per_step_final"]), touches, zs, z0, r["rotation"], int(mid))
    except (OSError, ValueError, KeyError, TypeError):
        return None


def x_zero_at_line(F, bm, ids, mid, ys, intr, mat, margin=5.0):
    """X steps where marker `mid` sits on the line through corner markers `ids` (the mat
    edge it must never cross) plus `margin` mm onto the board, the worst case over the Y
    positions `ys`. None if X does
    not run across that line, or runs toward it in +X (then the + end is past it)."""
    if any(i not in bm for i in ids) or mid not in F["b"]:
        return None
    P1, P2 = (ray_to_height(centre(bm[i]), 0.0, intr, mat) for i in ids)
    e = P2 - P1
    n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
    if n @ (F["b"][mid] - P1) < 0:                       # point the normal onto the board
        n = -n
    kx = n @ F["A"][:, 0]                               # mm toward the board per X step
    if kx <= 1e-4:
        return None
    xs = []
    for y in ys:
        c = n @ (F["A"][:, 1] * (y - F["s_mean"][1]) + F["b"][mid] - P1) - margin
        xs.append(F["s_mean"][0] - c / kx)
    return int(math.ceil(max(xs)))


def offer_save(args, game, link=None):
    """Writes the board calibration to the Uno's EEPROM (firmware 1.13 'cal') and to
    gantry_calibration.json, so the game uses it at the next start without any file."""
    new = {k: game[k] for k in ("a1", "h8", "filesAlongY", "fileVec", "rankVec", "spm", "zPick") if k in game}
    where = f"the Uno through the game server at {args.server}" if args.server else "the Uno (and gantry_calibration.json)"
    shown = ", ".join(f"{k} {v}" for k, v in new.items())
    if "x_travel_new" in game:
        shown += f", and x travel {game['x_travel_new']} (X 0 = line through markers 1-2; X is re-homed)"
    try:
        ans = input(f"Write {shown}\n  to {where}? [y/N] ")
    except EOFError:
        ans = ""
    if ans.strip().lower() != "y":
        print("Not written. The values are in", OUT_FILE)
        return
    if "x_travel_new" in game and link is not None:
        link.cmd(f"set x travel {game['x_travel_new']}")
        link.cmd("save")
        link.cmd("home x", timeout=10)
        end = time.time() + 120
        while time.time() < end:                       # wait for X to be homed at its new travel
            time.sleep(0.5)
            link.send("?\n")
            st = link.status
            if st and st["state"] == "IDLE" and st["homed"] & 1 and st["pos"][0] == game["x_travel_new"]:
                break
        else:
            print("  X did not report home at the new travel: check with 'cfg' and home it")
        print(f"X re-homed: soft limits now 0..{game['x_travel_new']} (0 = the markers 1-2 line)")
    if args.server:
        req = urllib.request.Request(args.server.rstrip("/") + "/api/calibration", data=json.dumps(new).encode(),
                                     method="POST", headers={"Content-Type": "application/json"})
        print("Server:", urllib.request.urlopen(req, timeout=15).read().decode())
        print("(the server log says whether it reached the Uno: 'saved to file and Uno')")
        return
    from arm_kinematics import cal_from_uno, save_calibration
    try:
        save_calibration(new, link)
        print("Written to the Uno's EEPROM and read back OK:", cal_from_uno(link.read_cal()))
    except GantryError as e:
        save_calibration(new)
        print(f"Could not write the Uno ({e}). Saved to gantry_calibration.json only - flash firmware 1.13.")


def sim_touch_off(world, g, m, sq, rot, state, pick_h=20.0):
    """The simulator's touch-off: a perfect operator puts the jaws on the square's centre
    (from the simulator's truth) and lowers them to pick_h mm above the mat."""
    col, row = square_to_cell(FILES.index(sq[0]), int(sq[1]) - 1, rot)
    phys = world.steps_for_finger(((col + 0.5) * CELL, (row + 0.5) * CELL))
    zp = (world.cfg["truth"]["finger_h_at_z0"] - pick_h) * world.z_spm
    cmd = [int(round(phys[0] - g.off[0])), int(round(phys[1] - g.off[1])), int(round(zp - g.off[2]))]
    z_was = int(m.st["pos"][2])
    m.move(*cmd[:2])
    m.move(z=cmd[2])
    state["touch_z"] = cmd[2]
    print(f"Touch-off {sq} (simulator: jaws put on the centre, {pick_h:.0f} mm above the mat): steps {cmd}")
    m.move(z=z_was)                                       # up again before moving on
    return cmd[0], cmd[1]


def run_sim(args):
    """The whole calibration against the simulated robot and camera, then the truth to compare."""
    from sim import world as sim_world
    world, link, cam = sim_world.make(overview=not args.no_window)
    args.calib = os.path.join(sim_world.ROOT, world.cfg["camera"]["calib"])
    if not args.no_touch:
        args.sim_touch = lambda m, sq, rot, state: sim_touch_off(world, link.sim, m, sq, rot, state)
    args.width, args.height = world.cfg["camera"]["size"]
    out = os.path.join(sim_world.ROOT, "sim_out")
    os.makedirs(out, exist_ok=True)
    os.chdir(out)                      # the calibration's files land here, not over the real ones
    import arm_kinematics              # (this one is an absolute path next to the module)
    arm_kinematics.CAL_FILE = os.path.join(out, "gantry_calibration.json")
    print(f"SIMULATOR: results go to {out}")
    try:
        run(args, cam=cam, link=link)
    finally:
        print()
        print(sim_world.truth_report(world, link.sim))
        cam.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=2592)
    ap.add_argument("--height", type=int, default=1520)
    ap.add_argument("--calib", help="camera calibration file (default: focal length from the mat)")
    ap.add_argument("--port", help="Arduino serial port (default: auto)")
    ap.add_argument("--server", help="game server URL, e.g. http://raspberrypi.local:8080 (Arduino on the Pi)")
    ap.add_argument("--home", action="store_true", default=True, help=argparse.SUPPRESS)
    ap.add_argument("--no-home", dest="home", action="store_false",
                    help="don't home at the start (default: home every run, Z first, X at +, Y at -)")
    ap.add_argument("--x", type=int, nargs=2, metavar=("MIN", "MAX"), help="X sweep range, steps")
    ap.add_argument("--y", type=int, nargs=2, metavar=("MIN", "MAX"), help="Y sweep range, steps")
    ap.add_argument("--grid", type=int, nargs=2, default=[5, 4], metavar=("NX", "NY"))
    ap.add_argument("--frames", type=int, default=8, help="camera frames averaged per point")
    ap.add_argument("--settle", type=float, default=0.5, help="seconds to wait after a move")
    ap.add_argument("--overshoot", type=int, default=20, help="approach distance, steps (takes up backlash; 20 = ~3 mm)")
    ap.add_argument("--ids", type=int, nargs="+", default=[6, 4], help="gripper marker IDs")
    ap.add_argument("--size", type=float, default=22.5, help="gripper marker size, mm (black square)")
    ap.add_argument("--board-ids", type=int, nargs="+", default=[0, 1, 2, 3])
    ap.add_argument("--board-size", type=float, default=43.1, help="corner marker size, mm")
    ap.add_argument("--rotation", type=int, choices=range(4), help="a1 corner (as vision_live); default: guess")
    ap.add_argument("--touch", nargs="+", default=["a1", "h8"],
                    help="touch-off squares; two far apart set the exact scale (default a1 h8)")
    ap.add_argument("--no-touch", action="store_true", help="skip the touch-off")
    ap.add_argument("--touch-off", action="store_true",
                    help="do the touch-off by hand (again): saves where the fingers are for automatic runs")
    ap.add_argument("--spm", type=float, default=6.25, help="steps/mm when no hand touch-off was ever done")
    ap.add_argument("--ask", action="store_true", help="ask before writing to the Uno (default: write)")
    ap.add_argument("--x-line-tol", type=int, default=16, help="steps X 0 may be off the line before it is moved")
    ap.add_argument("--no-window", action="store_true")
    ap.add_argument("--sim", action="store_true",
                    help="run against the 3D simulator (sim/robot_sim.json) instead of the robot; "
                         "results go to sim_out/, the real calibration files are not touched")
    ap.add_argument("--manual-range", action="store_true", help="drive to two board corners by hand instead of finding the board")
    ap.add_argument("--auto-margin", type=float, default=50.0, help="mm the automatic sweep stays inside the corner markers")
    ap.add_argument("--no-fence", action="store_true", help="let the gripper leave the board markers (not recommended)")
    ap.add_argument("--fence-id", type=int, default=6, help="gripper marker kept inside the corner markers")
    ap.add_argument("--fence-margin", type=float, default=0.0, help="mm to keep inside the corner marker centres")
    ap.add_argument("--x-line", type=int, nargs=2, default=[1, 2], metavar=("ID", "ID"),
                    help="corner markers whose line X 0 is moved to (the X soft limit), default 1 2")
    ap.add_argument("--no-x-line", action="store_true", help="leave X 0 where it is")
    ap.add_argument("--x-line-margin", type=float, default=5.0, help="mm X 0 stays on the board side of that line")
    args = ap.parse_args()
    for t in args.touch:
        if len(t) != 2 or t[0] not in FILES or t[1] not in "12345678":
            raise SystemExit(f"--touch: {t!r} is not a square like a1")
    try:
        if args.sim:
            run_sim(args)
        else:
            run(args)
    except KeyboardInterrupt:
        if _LINK[0] is not None:
            try:
                _LINK[0].send("stop\n")
                print("\nStopped the machine.")
            except Exception:
                pass
        raise SystemExit("Interrupted.")


if __name__ == "__main__":
    main()
