"""
Camera check of where the gripper really is over the mat, for the nudge before each
pick and drop (ArmKinematics.vision_fix).

How it measures: the camera never moves, so the mat's pose in the picture is fixed
(saved once from a clear-board picture, `board_pose`). The gripper marker (ID 6) rides at
a known height above the mat, so the line of sight through its centre meets that height
at one point; the jaws sit a fixed `offset_mm` from it on the mat. This does not depend on
the marker's printed size, which a single camera cannot tell apart from its distance.

What has to be known (gripper_vision.json), per Z level the gripper works at:
  levels     [{"z": steps, "height_mm": marker above the mat, "offset_mm": jaws minus marker}]
             Between levels both are interpolated in Z (the Z axis may lean, so the jaw
             offset can change with height); a little past them they are extrapolated.
  z_spm      Z steps per mm, only used with a single level
`teach()` adds or replaces a level: centre the jaws by hand over a square at that Z and
call it for that square; two squares far apart (a1 and h8) give the height as well.
Outside the taught Z range (+- z_tolerance) a measurement is `trusted: False` and the arm
only logs it.

Mat coordinates: mm from the mat's corner, x along the 12 columns, y along the 8 rows
(cell (col, row) has its centre at ((col + .5) * 50, (row + .5) * 50)).
"""
import json
import math
import os
import threading
import time

import cv2
import numpy as np

import aruco_pose as AP

HERE = os.path.dirname(os.path.abspath(__file__))
FILE = os.path.join(HERE, "gripper_vision.json")
CALIB = os.path.join(HERE, "camera_calib.npz")

# centres of the four corner markers on the mat (mm) - same as gantry_calibrate.BOARD_MARKER_XY
BOARD_MARKER_XY = {2: (-25.0, -25.0), 0: (625.0, -25.0), 3: (625.0, 425.0), 1: (-25.0, 425.0)}

DEFAULTS = {
    "marker_id": 6,
    "height_mm": None,
    "z_ref": None,
    "z_spm": 100.0,          # T8 lead screw, full step (the simulator's value; not measured on the robot)
    "offset_mm": [0.0, 0.0],
    "board_pose": None,      # {"rv": [...], "tv": [...]} on undistorted pictures (K, no distortion)
    "z_tolerance": 300,      # a height taught within this many Z steps counts as the same height
    "camera_moved_px": 14.0, # corner markers further than this from where the saved pose puts them
    "levels": [],            # [{"z", "height_mm", "offset_mm"}], see above
    "taught": [],            # [{"square", "mat", "px", "z", "t"}]
}


def load():
    d = dict(DEFAULTS)
    try:
        with open(FILE) as f:
            d.update(json.load(f))
    except (OSError, ValueError):
        pass
    return d


def save(d):
    tmp = FILE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=2)
    os.replace(tmp, FILE)


def _centre(pts):
    """Where a square's diagonals cross (its true centre under perspective)."""
    p0, p1, p2, p3 = pts
    d1, d2 = p2 - p0, p3 - p1
    try:
        s, _ = np.linalg.solve(np.array([d1, -d2]).T, p1 - p0)
    except np.linalg.LinAlgError:
        return pts.mean(0)
    return p0 + s * d1


class GripperVision:
    def __init__(self, frame_fn, calib_file=CALIB):
        self.frame_fn = frame_fn
        self.calib_file = calib_file
        self.cfg = load()
        self.lock = threading.RLock()
        self.last = None                    # the latest measurement, for the dashboard
        self._K = None
        self.det = AP.make_detector(cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX,
                                    cornerRefinementWinSize=4,
                                    minMarkerDistanceRate=0.01)   # the top marker sits close to the back one

    # ---------- camera geometry ----------
    def _intrinsics(self):
        if self._K is None:
            z = np.load(self.calib_file)
            self._K = (np.float64(z["K"]), np.float64(z["dist"]), tuple(int(v) for v in z["size"]))
        return self._K

    def _pose(self, bp=None):
        """(R, t) of the mat in the camera: `bp` ({"rv", "tv"}) or the saved board_pose."""
        bp = bp or self.cfg.get("board_pose")
        if not bp:
            return None
        R, _ = cv2.Rodrigues(np.float64(bp["rv"]))
        return R, np.float64(bp["tv"]).reshape(3)

    def pose_from_grid(self, frame):
        """The mat's pose {"rv", "tv"} in a raw picture, from the 12 x 8 grid's outer corners
        (board_vision.find_board): mat (0, 0), (600, 0), (600, 400), (0, 400)."""
        import board_vision as bv
        r = bv.find_board(frame)
        if not r.get("ok"):
            raise RuntimeError("the mat grid was not found: " + str(r.get("message")))
        K, D, _ = self._intrinsics()
        obj = np.float64([[0, 0, 0], [600, 0, 0], [600, 400, 0], [0, 400, 0]])
        ok, rv, tv = cv2.solvePnP(obj, np.float64(r["corners"]), K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            raise RuntimeError("could not work out the mat's pose from the grid")
        return {"rv": [float(v) for v in rv.ravel()], "tv": [float(v) for v in tv.ravel()]}

    def refresh_pose(self, frame=None, why="asked"):
        """Measures the mat's pose again from the grid in a picture (the live one by default),
        checks it against the corner markers in view and saves it as board_pose. The pose it
        replaces is kept as board_pose_legacy (the pictures logged with it are fitted with it).
        Returns {"ok", "markers_px", "shift_px", ...}; raises RuntimeError when it cannot."""
        frame = self.frame_fn() if frame is None else frame
        if frame is None:
            raise RuntimeError("no picture from the camera")
        bp = self.pose_from_grid(frame)
        look = self._look(frame) if hasattr(self, "_look") else {}
        look = {i: p for i, p in look.items() if i in BOARD_MARKER_XY}
        old = self.cfg.get("board_pose")
        new_err = self.camera_check(look, bp) if look else None
        old_err = self.camera_check(look, old) if (look and old) else None
        if new_err is not None and new_err > float(self.cfg["camera_moved_px"]):
            raise RuntimeError(f"the grid's pose puts the corner markers {new_err:.0f} px off: not saved")
        d = load()
        if old and not d.get("board_pose_legacy"):
            d["board_pose_legacy"] = old          # the pose the logged pictures were taken with
        bp["t"] = round(time.time(), 2)
        bp["why"] = why
        d["board_pose"] = bp
        save(d)
        self.cfg = d
        print(f"[camera] mat pose measured again from the grid ({why}): corner markers "
              f"{'-' if new_err is None else f'{new_err:.1f} px'} (old pose {'-' if old_err is None else f'{old_err:.0f} px'})")
        return {"ok": True, "markers": sorted(look), "markers_px": None if new_err is None else round(new_err, 1),
                "old_pose_px": None if old_err is None else round(old_err, 1), "pose": bp}

    def hit(self, px, h, pose=None):
        """Mat (x, y) mm where the line of sight through undistorted pixel px is h mm above the mat."""
        K = self._intrinsics()[0]
        R, t = pose or self._pose()
        cam = -R.T @ t
        d = R.T @ np.linalg.inv(K) @ np.array([px[0], px[1], 1.0])
        s = (-h - cam[2]) / d[2]            # above the mat is -z in the mat frame
        return (cam + s * d)[:2]

    def _levels(self):
        lv = sorted(self.cfg.get("levels") or [], key=lambda l: l["z"])
        if not lv and self.cfg.get("height_mm") is not None and self.cfg.get("z_ref") is not None:
            lv = [{"z": self.cfg["z_ref"], "height_mm": self.cfg["height_mm"], "offset_mm": self.cfg["offset_mm"]}]
        return lv

    def _interp(self, z, key):
        lv = self._levels()
        if not lv:
            return None
        if len(lv) == 1:
            v = np.float64(lv[0][key])
            if key == "height_mm":
                v = v + (float(lv[0]["z"]) - float(z)) / float(self.cfg.get("z_spm") or 100.0)
            return v
        i = 0                                   # the two levels around z (or the end pair)
        while i < len(lv) - 2 and z > lv[i + 1]["z"]:
            i += 1
        a, b = lv[i], lv[i + 1]
        t = (float(z) - a["z"]) / float(b["z"] - a["z"])
        return np.float64(a[key]) + t * (np.float64(b[key]) - np.float64(a[key]))

    def height_at(self, z):
        v = self._interp(z, "height_mm")
        return None if v is None else float(v)

    def offset_at(self, z):
        v = self._interp(z, "offset_mm")
        return np.zeros(2) if v is None else np.float64(v)

    def trusted_at(self, z):
        lv = self._levels()
        tol = float(self.cfg.get("z_tolerance") or 300)
        if len(lv) >= 2:
            return lv[0]["z"] - tol <= float(z) <= lv[-1]["z"] + tol
        return len(lv) == 1 and abs(float(z) - lv[0]["z"]) <= tol and len(self.cfg.get("taught") or []) >= 2

    # ---------- pictures ----------
    def _look(self, frame):
        """Undistorted centres {id: (x, y)} of the gripper and corner markers in one picture."""
        K, D, size = self._intrinsics()
        h, w = frame.shape[:2]
        if (w, h) != size:
            raise RuntimeError(f"the camera gives {w} x {h} but its calibration is for {size[0]} x {size[1]}")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.det.detectMarkers(gray)
        out = {}
        if ids is None:
            return out
        want = {int(self.cfg["marker_id"]), *BOARD_MARKER_XY}
        seen = {}
        for c, i in zip(corners, ids.ravel()):
            i = int(i)
            if i in want:
                seen[i] = None if i in seen else c.reshape(4, 2)
        for i, c in seen.items():
            if c is None:
                continue                    # the same ID twice: ambiguous
            u = cv2.undistortPoints(c.reshape(-1, 1, 2).astype(np.float64), K, D, P=K).reshape(4, 2)
            out[i] = _centre(u)
        return out

    def camera_check(self, look, bp=None):
        """Pixels between the corner markers seen and where the saved mat pose (or `bp`) puts them (None = none seen)."""
        K = self._intrinsics()[0]
        R, t = self._pose(bp)
        rv = cv2.Rodrigues(R)[0]
        errs = []
        for i, xy in BOARD_MARKER_XY.items():
            if i in look:
                p, _ = cv2.projectPoints(np.float64([[xy[0], xy[1], 0.0]]), rv, t, K, None)
                errs.append(float(np.linalg.norm(p.reshape(2) - look[i])))
        return max(errs) if errs else None

    def pixels(self, n=3, skip=2, timeout=2.5):
        """The gripper marker's centre (undistorted px), median of n fresh pictures taken after
        `skip` more (the camera's buffer may still hold pictures from while it was moving)."""
        mid = int(self.cfg["marker_id"])
        got, moved, last, k = [], [], None, 0
        t_end = time.time() + timeout
        while len(got) < n and time.time() < t_end:
            f = self.frame_fn()
            if f is None or f is last:
                time.sleep(0.02)
                continue
            last = f
            k += 1
            if k <= skip:
                continue
            look = self._look(f)
            m = self.camera_check(look)
            if m is not None:
                moved.append(m)
            if mid in look:
                got.append(look[mid])
        if not got:
            return None, (max(moved) if moved else None), "the gripper marker is not in view"
        return np.median(np.float64(got), axis=0), (max(moved) if moved else None), None

    # ---------- measuring ----------
    def measure(self, z, n=3):
        """Where the jaws are on the mat now: {"mat": [x, y], "trusted": bool, ...} or {"error": why}."""
        with self.lock:
            self.cfg = load()
            if self._pose() is None:
                return self._keep({"error": "no saved mat pose (board_pose) in gripper_vision.json"})
            h = self.height_at(z)
            if h is None:
                return self._keep({"error": "the marker height is not taught yet"})
            px, moved, why = self.pixels(n=n)
            if why:
                return self._keep({"error": why, "camera_px": moved})
            if moved is not None and moved > float(self.cfg["camera_moved_px"]):
                return self._keep({"error": f"the camera has moved ({moved:.0f} px off the saved mat pose)",
                                   "camera_px": round(moved, 1)})
            xy = self.hit(px, h) + self.offset_at(z)
            return self._keep({"mat": [round(float(v), 2) for v in xy], "px": [round(float(v), 1) for v in px],
                               "height_mm": round(h, 1), "z": z, "trusted": self.trusted_at(z),
                               "camera_px": None if moved is None else round(moved, 1)})

    def _keep(self, r):
        r["t"] = time.time()
        self.last = r
        return r

    # ---------- teaching ----------
    def teach(self, square, mat_xy, z, n=5):
        """The jaws are centred by hand over `square` (its centre at mat_xy, mm) with Z at z.
        Two or more squares taught at the same Z (far apart) fit the marker height and the
        jaw offset; one alone only moves the offset."""
        with self.lock:
            cfg = load()
            self.cfg = cfg
            if self._pose() is None:
                raise RuntimeError("no saved mat pose (board_pose) in gripper_vision.json")
            px, moved, why = self.pixels(n=n)
            if why:
                raise RuntimeError(why)
            if moved is not None and moved > float(cfg["camera_moved_px"]):
                raise RuntimeError(f"the camera has moved ({moved:.0f} px off the saved mat pose)")
            tol = float(cfg.get("z_tolerance") or 300)
            pts = [p for p in cfg.get("taught") or [] if abs(p["z"] - z) <= tol and p["square"] != square]
            pts.append({"square": square, "mat": [float(v) for v in mat_xy], "px": [float(v) for v in px],
                        "z": int(z), "t": time.time()})
            spread = max((math.dist(a["mat"], b["mat"]) for a in pts for b in pts), default=0.0)
            if len(pts) >= 2 and spread >= 150:
                h, off, rms = self._fit(pts)
                zl = int(round(np.mean([p["z"] for p in pts])))
                res = {"fitted": True, "height_mm": round(h, 1), "rms_mm": round(rms, 2)}
            else:
                h = self.height_at(z)
                if h is None:
                    raise RuntimeError("the marker height is not known yet: teach a second square far "
                                       "from this one (a1 and h8) at the same Z")
                off = np.float64(mat_xy) - self.hit(px, h)
                zl = int(z)
                res = {"fitted": False, "height_mm": round(h, 1),
                       "note": "offset only - teach a square at least 150 mm away at the same Z to fit the height"}
            level = {"z": zl, "height_mm": round(float(h), 2), "offset_mm": [round(float(v), 2) for v in off]}
            cfg["levels"] = sorted([l for l in self._levels() if abs(l["z"] - zl) > tol] + [level], key=lambda l: l["z"])
            cfg["offset_mm"] = level["offset_mm"]
            cfg["taught"] = [p for p in cfg.get("taught") or [] if abs(p["z"] - z) > tol] + pts
            save(cfg)
            self.cfg = cfg
            res.update(offset_mm=level["offset_mm"], z=zl, squares=[p["square"] for p in pts], levels=cfg["levels"])
            return res

    def _fit(self, pts):
        best = None
        for h in np.arange(20.0, 260.0, 0.1):
            hits = np.float64([self.hit(p["px"], h) for p in pts])
            off = (np.float64([p["mat"] for p in pts]) - hits).mean(0)
            r = np.float64([p["mat"] for p in pts]) - hits - off
            ss = float((r ** 2).sum())
            if best is None or ss < best[0]:
                best = (ss, h, off)
        ss, h, off = best
        return float(h), off, math.sqrt(ss / len(pts))

    def status(self):
        c = load()
        return {"levels": c.get("levels"), "height_mm": c.get("height_mm"), "z_ref": c.get("z_ref"),
                "z_spm": c.get("z_spm"), "offset_mm": c.get("offset_mm"), "board_pose": bool(c.get("board_pose")),
                "taught": [{"square": p["square"], "z": p["z"]} for p in c.get("taught") or []],
                "last": self.last}
