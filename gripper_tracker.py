"""
Where the jaws are, from every gripper marker the camera can see (a rigid-body "tf tree").

The gripper carries several ArUco plates (gripper_body.json, from the CAD by
tools/gripper_from_step.py): ID 6 on the servo's top, ID 4 on its back, one on the
extender. The CAD gives each plate's centre relative to the jaw centre (TCP: midway between
the jaw tips, at their bottom). The gripper only translates (X, Y, Z gantry, no wrist), so

    marker centre (mat)  =  TCP (mat)  +  R * (CAD offset + small per-plate fix)

with R the gripper's attitude on the board (square to it, plus a small calibrated tilt).
Each picture gives the marker centres' pixels; the TCP (x, y, height) is the point whose
marker centres project onto them (Gauss-Newton). Two or more markers fix the height on
their own (their known spacing is a stereo baseline); with one, the height comes from the
Z model: TCP height = h0 - mm_per_step * Z.

The model (gripper_track.json) is fitted from logged pictures (gripper_track_obs.jsonl):
  - the sweep (VisionCalibrator mode "model"): a few squares, several Z each, board clear,
  - every measurement the closed loop makes in games,
  - hand-taught squares (jaws centred by eye: the truth for the TCP offset).
Unknowns: tilt R (3), h0, mm_per_step, Z lean (2), TCP fix (2), per-plate fixes (3 each,
held near 0) and the gripper's x, y at each logged gantry position. Moving Z at one place
is parallax on its own, so the sweep pins the height model even with one marker in view.

Same interface as vision_correct.GripperVision (measure / teach / trusted_at / status), so
ArmKinematics.vision_fix and VisionCalibrator use it unchanged. Mat frame as there: x along
the columns, y along the rows, (x, y, -h) in 3D (the board pose's z points into the mat).
"""
import json
import math
import os
import time

import cv2
import numpy as np

import aruco_pose as AP
from vision_correct import BOARD_MARKER_XY, CALIB, GripperVision, _centre

HERE = os.path.dirname(os.path.abspath(__file__))
BODY_FILE = os.path.join(HERE, "gripper_body.json")
TRACK_FILE = os.path.join(HERE, "gripper_track.json")
OBS_FILE = os.path.join(HERE, "gripper_track_obs.jsonl")

TRACK_DEFAULTS = {
    "ids": {},                 # role -> marker ID, overrides gripper_body.json (null = learn it)
    "yaw90": 0,                # quarter turns of the gripper about the vertical vs the CAD's
    "rot": [0.0, 0.0, 0.0],    # small attitude correction (rotation vector, rad), mat frame
    "marker_fix": {},          # role -> [dx, dy, dh] mm, where a plate really is vs the CAD
    "plate_offset": {},        # role -> [dx, dy, dh] mm, where a marker with no CAD ID (the extender)
                               # really sits vs its CAD plate, measured by fit() from the pictures
    "tcp_fix": [0.0, 0.0],     # mm added to the TCP on the mat (from hand-taught squares)
    "h0": None,                # TCP height (mm above the mat) at Z 0 - None until fitted
    "mm_per_step": 0.01,       # Z: mm the gripper drops per step (fitted; 100 steps/mm at quarter step)
    "z_steps_per_mm": 100.0,   # Z drive: T8 lead screw, 8 mm per turn, 200 full steps per turn = 25 steps/mm
                               # (the camera measured 25.09 on 2026-11-25), x4: quarter steps since then
    "z_spm_sigma": 0.01,       # how sure that is (relative): with the Z scale pinned, the parallax between
                               # heights pins the jaw height - no touch-off needed
    "top_to_tip_mm": 100.0,    # top marker (ID 6) face down to the OPEN jaw tips, measured on the gripper
                               # (2026-11-25; the CAD says 115.6, which put the tips below the mat). The model's
                               # TCP is the open jaw tips; the other plates keep their CAD places relative to it.
    "closed_extra_mm": 20.0,   # closed jaw tips reach this much lower than open ones (top marker: ~120 mm)
    "top_marker_mm": 22.32,    # printed black square of the top marker (from its size vs Z, 2026-11-25)
    "top_h_sigma": 2.0,        # 1-sigma of one picture's top-marker height (from its size, against the mat)
    "lean": [0.0, 0.0],        # mm the TCP moves on the mat per Z step (a leaning Z axis)
    "h0_prior": 125.0,         # guess before any fit: old gripper's TCP at Z 0, new jaws 7 mm longer
    "h_sigma": None,           # 1-sigma of the Z model's height, mm (from the fit)
    "px_sigma": 0.5,           # marker centre noise, px
    "max_resid_px": 6.0,       # a marker this far from the others' solution is dropped
    "z_margin": 6000,          # trusted this many Z steps outside the fitted range (60 mm)
    "obs_since": 0,            # pictures logged before this time are not used by fit()
    "fit": None,
}
BOARD_IDS = set(BOARD_MARKER_XY)
OBS_KEEP = 4000


def _load(path, defaults=None):
    d = dict(defaults or {})
    try:
        with open(path) as f:
            d.update(json.load(f))
    except (OSError, ValueError):
        pass
    return d


def _save(path, d):
    with open(path + ".tmp", "w") as f:
        json.dump(d, f, indent=1)
    os.replace(path + ".tmp", path)


def load_track():
    return _load(TRACK_FILE, TRACK_DEFAULTS)


def load_body(track=None):
    """The CAD body, with the TCP moved to the measured open jaw tips (track top_to_tip_mm):
    every plate's height above the TCP shifts by the same amount, so the plates keep their
    places relative to each other."""
    b = _load(BODY_FILE)
    if not b.get("markers"):
        raise RuntimeError("no gripper_body.json: run tools/gripper_from_step.py on the gripper's STEP")
    t = load_track() if track is None else track
    top = next((m for m in b["markers"] if m["name"] == "top"), None)
    tt = t.get("top_to_tip_mm")
    if top is not None and tt is not None:
        d = float(tt) - float(top["centre"][2])
        for m in b["markers"]:
            m["centre"] = [m["centre"][0], m["centre"][1], round(float(m["centre"][2]) + d, 3)]
        b["tip_shift_mm"] = round(d, 3)
    for m in b["markers"]:                  # markers stuck on away from their CAD plate (fit())
        off = (t.get("plate_offset") or {}).get(m["name"])
        if off:
            m["centre"] = [round(float(c) + float(o), 3) for c, o in zip(m["centre"], off)]
    return b


def rz90(k):
    c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][int(k) % 4]
    return np.float64([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def attitude(rot, k):
    return cv2.Rodrigues(np.float64(rot).reshape(3, 1))[0] @ rz90(k)


def mat3(v):
    """mat (x, y, h) -> 3D mat frame (x, y, -h)."""
    v = np.float64(v)
    return v * np.float64([1, 1, -1])


class Model:
    """The fitted gripper model in arrays, for fast solving."""

    def __init__(self, body, track):
        self.track = track
        ids = {m["name"]: m.get("id") for m in body["markers"]}
        ids.update({k: v for k, v in (track.get("ids") or {}).items()})
        self.role_of = {int(v): k for k, v in ids.items() if v is not None}
        self.ids = ids
        self.vec = {}                       # role -> 3D mat-frame offset (with fix), before R
        for m in body["markers"]:
            fix = (track.get("marker_fix") or {}).get(m["name"], [0, 0, 0])
            self.vec[m["name"]] = mat3(np.float64(m["centre"]) + np.float64(fix))
        self.R = attitude(track.get("rot") or [0, 0, 0], track.get("yaw90", 0))
        self.h0 = track.get("h0")
        self.mps = float(track.get("mm_per_step") or 0.01)

    def h_at(self, z):
        h0 = self.h0 if self.h0 is not None else float(self.track.get("h0_prior") or 125.0)
        return h0 - self.mps * float(z)

    def h_sigma(self, z):
        if self.h0 is None:
            return 40.0
        f = self.track.get("fit") or {}
        cov = f.get("hs_cov")
        if cov:
            j = np.float64([1.0, -float(z)])
            return float(max(0.2, math.sqrt(max(0.0, j @ np.float64(cov) @ j)) + (self.track.get("h_sigma") or 0.3)))
        return float(self.track.get("h_sigma") or 1.0)


class GripperTracker(GripperVision):
    def __init__(self, frame_fn, calib_file=CALIB, pos_fn=None):
        super().__init__(frame_fn, calib_file)
        self.pos_fn = pos_fn                # () -> (x, y, z) steps of the gantry now, or None
        self.last_fit = None

    # ---------- geometry ----------
    def _cam(self):
        K = self._intrinsics()[0]
        R, t = self._pose()
        return K, R, t

    def project(self, P, pose=None):
        """Undistorted pixels of mat points P (N x 3) with the saved mat pose, or `pose` (R, t)."""
        K = self._intrinsics()[0]
        R, t = pose or self._pose()
        X = np.atleast_2d(P) @ R.T + t
        uv = X @ K.T
        return uv[:, :2] / uv[:, 2:3]

    def _obs_poses(self, obs):
        """The mat pose each logged picture was taken with: ([(R, t), ...], index per picture).
        Pictures from before poses were logged use board_pose_legacy (the pose they were taken with)."""
        legacy = self.cfg.get("board_pose_legacy") or self.cfg.get("board_pose")
        poses, keys, idx = [], {}, []
        for o in obs:
            bp = o.get("pose") or legacy
            if not bp:
                raise RuntimeError("no saved mat pose (board_pose) in gripper_vision.json")
            k = tuple(np.round(np.float64(bp["rv"]), 6)) + tuple(np.round(np.float64(bp["tv"]), 3))
            if k not in keys:
                keys[k] = len(poses)
                poses.append(self._pose(bp))
            idx.append(keys[k])
        return poses, np.int64(idx)

    def _project_obs(self, P, pose_of_row, poses):
        """project() with each row in its own picture's pose."""
        if len(poses) == 1:
            return self.project(P, poses[0])
        out = np.empty((len(P), 2))
        for k, ps in enumerate(poses):
            m = pose_of_row == k
            if m.any():
                out[m] = self.project(P[m], ps)
        return out

    def model(self):
        return Model(load_body(), load_track())

    # ---------- pictures ----------
    def _look_all(self, frame):
        """Undistorted centres {id: (u, v)} of every marker in one picture (IDs seen twice dropped)."""
        K, D, size = self._intrinsics()
        h, w = frame.shape[:2]
        if (w, h) != size:
            raise RuntimeError(f"the camera gives {w} x {h} but its calibration is for {size[0]} x {size[1]}")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids, _ = self.det.detectMarkers(gray)
        seen = {}
        if ids is None:
            return {}
        for c, i in zip(corners, ids.ravel()):
            i = int(i)
            seen[i] = None if i in seen else c.reshape(4, 2)
        out = {}
        self._raw_corners = {i: c for i, c in seen.items() if c is not None}
        for i, c in seen.items():
            if c is not None:
                u = cv2.undistortPoints(c.reshape(-1, 1, 2).astype(np.float64), K, D, P=K).reshape(4, 2)
                out[i] = _centre(u)
        return out

    def pixels_all(self, n=3, skip=2, timeout=2.5):
        """Median centre per marker over n fresh pictures (after skipping `skip`, which may be
        from while the gantry was moving): ({id: [u, v]}, camera drift px, error or None)."""
        got, moved, last, k, tops = [], [], None, 0, []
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
            look = self._look_all(f)
            th = self._top_height()
            if th is not None:
                tops.append(th)
            m = self.camera_check(look)
            if m is not None:
                moved.append(m)
            got.append({i: p for i, p in look.items() if i not in BOARD_IDS})
        if not got:
            return {}, None, "no pictures from the camera"
        ids = {i for g in got for i in g}
        px = {}
        for i in ids:
            pts = [g[i] for g in got if i in g]
            if len(pts) * 2 >= len(got):         # seen in at least half the pictures
                px[i] = np.median(np.float64(pts), axis=0)
        self.last_top_h = float(np.median(tops)) if len(tops) * 2 >= len(got) else None
        return px, (max(moved) if moved else None), None

    def _top_height(self):
        """Height (mm above the mat) of the top marker in the last picture, from its size:
        it lies flat, so the camera sees it D / (D - h) times bigger than if it lay on the mat.
        None when it is not in view."""
        top = next((m.get("id") for m in load_body()["markers"] if m["name"] == "top"), None)
        top = (load_track().get("ids") or {}).get("top", top)
        c = (getattr(self, "_raw_corners", None) or {}).get(top)
        pose = self._pose()
        if c is None or pose is None:
            return None
        K, D, _ = self._intrinsics()

        class _I:
            pass
        _I.K, _I.dist = K, D
        p = AP.flat_pose(c, float(load_track().get("top_marker_mm") or 22.32), _I, pose)
        return None if p is None else float(p["height"])

    # ---------- one picture -> TCP ----------
    def solve(self, px, z, mdl=None):
        """TCP from marker centres {id: (u, v)} with Z at z (steps). Returns a dict with
        p (mat x, y, h of the TCP before tcp_fix), used roles, residuals, sigmas."""
        mdl = mdl or self.model()
        use = [(mdl.role_of[i], np.float64(uv)) for i, uv in px.items() if i in mdl.role_of]
        if not use:
            seen = sorted(i for i in px)
            return {"error": "no gripper marker in view" + (f" (IDs seen: {seen})" if seen else "")}
        hp, sh = mdl.h_at(z), mdl.h_sigma(z)
        sp = float(mdl.track.get("px_sigma") or 0.5)
        dropped = []
        while True:
            V = np.float64([mdl.R @ mdl.vec[r] for r, _ in use])
            U = np.float64([uv for _, uv in use])
            # start: the first marker's line of sight at its height from the Z model
            h_m = hp - V[0][2]
            p = np.r_[self.hit(U[0], h_m) - V[0][:2], hp]

            def res(p):
                P = np.c_[np.full(len(V), p[0]), np.full(len(V), p[1]), np.full(len(V), -p[2])] + V
                return np.r_[((self.project(P) - U) / sp).ravel(), (p[2] - hp) / sh]

            for _ in range(12):
                r0 = res(p)
                J = np.empty((len(r0), 3))
                for j in range(3):
                    d = np.zeros(3)
                    d[j] = 0.01
                    J[:, j] = (res(p + d) - r0) / 0.01
                step = np.linalg.lstsq(J, -r0, rcond=None)[0]
                p = p + step
                if np.abs(step).max() < 1e-4:
                    break
            r = res(p)
            e = (r[:-1] * sp).reshape(-1, 2)
            en = np.linalg.norm(e, axis=1)
            if len(use) > 1 and en.max() > float(mdl.track.get("max_resid_px") or 6.0):
                dropped.append(use[int(en.argmax())][0])
                use = [u for j, u in enumerate(use) if j != int(en.argmax())]
                continue
            break
        try:
            cov = np.linalg.inv(J.T @ J)
            sig = np.sqrt(np.clip(np.diag(cov), 0, None))
        except np.linalg.LinAlgError:
            sig = np.full(3, np.nan)
        return {"p": p, "roles": [u[0] for u in use], "resid_px": {u[0]: round(float(v), 2) for u, v in zip(use, en)},
                "sigma_mm": [round(float(v), 2) for v in sig], "dropped": dropped,
                "h_from": "markers" if sig[2] < 0.5 * sh else "z model"}

    # ---------- measuring ----------
    def _pos(self):
        try:
            return self.pos_fn() if self.pos_fn else None
        except Exception:
            return None

    def trusted_at(self, z):
        t = load_track()
        f = t.get("fit") or {}
        if t.get("h0") is None or not f.get("ok"):
            return False
        lo, hi = f.get("z_range") or [0, 0]
        m = float(t.get("z_margin") or 6000) if f.get("multi_z") else 1200.0
        return lo - m <= float(z) <= hi + m

    def measure(self, z=None, n=3, log="measure", truth=None, site=None, h_truth=None, h_truth_sigma=None, skip=2, keep=True):
        """Where the jaws are on the mat now: {"mat": [x, y], "trusted": bool, ...} or {"error": why}."""
        with self.lock:
            self.cfg = __import__("vision_correct").load()
            if self._pose() is None:
                return self._keep({"error": "no saved mat pose (board_pose) in gripper_vision.json"})
            pos = self._pos()
            if z is None:
                if pos is None:
                    return self._keep({"error": "no Z position"})
                z = pos[2]
            px, moved, why = self.pixels_all(n=n, skip=skip)
            if why:
                return self._keep({"error": why, "camera_px": moved})
            if moved is not None and moved > float(self.cfg["camera_moved_px"]):
                # the camera was knocked: measure the mat again from its grid, then look again
                try:
                    self.refresh_pose(why=f"camera moved {moved:.0f} px")
                    px, moved, why = self.pixels_all(n=n, skip=skip)
                    if why:
                        return self._keep({"error": why, "camera_px": moved})
                except RuntimeError as e:
                    return self._keep({"error": f"the camera has moved ({moved:.0f} px off the saved mat pose) "
                                                f"and the mat could not be measured again: {e}", "camera_px": round(moved, 1)})
                if moved is not None and moved > float(self.cfg["camera_moved_px"]):
                    return self._keep({"error": f"the camera has moved ({moved:.0f} px off the mat pose, even after "
                                                f"measuring it again)", "camera_px": round(moved, 1)})
            h_top = getattr(self, "last_top_h", None)
            if log:
                self._log_obs(log, z, pos, px, truth, site, h_truth, h_truth_sigma, h_top)
            mdl = self.model()
            s = self.solve(px, z, mdl)
            if "error" in s:
                return self._keep({"error": s["error"], "camera_px": moved})
            p = s["p"]
            fix = np.float64(mdl.track.get("tcp_fix") or [0, 0])
            xy = p[:2] + fix
            top = next((i for i, r in mdl.role_of.items() if r == "top"), None)
            done = self._keep if keep else (lambda r_: r_)
            return done({
                "mat": [round(float(v), 2) for v in xy], "height_mm": round(float(p[2]), 1),
                "z": int(z), "trusted": self.trusted_at(z), "markers": s["roles"], "resid_px": s["resid_px"],
                "sigma_mm": s["sigma_mm"], "h_from": s["h_from"], "dropped": s["dropped"],
                "px": [round(float(v), 1) for v in px[top]] if top in px else None,
                "seen_ids": sorted(int(i) for i in px),
                "top_marker_mm": None if h_top is None else round(h_top, 1),
                "camera_px": None if moved is None else round(moved, 1)})

    def _log_obs(self, kind, z, pos, px, truth=None, site=None, h_truth=None, h_truth_sigma=None, h_top=None):
        o = {"t": round(time.time(), 2), "kind": kind, "z": int(z),
             "steps": [int(pos[0]), int(pos[1])] if pos is not None else None,
             "px": {str(i): [round(float(v), 2) for v in uv] for i, uv in px.items()}}
        bp = self.cfg.get("board_pose")
        if bp:
            o["pose"] = {"rv": [round(float(v), 7) for v in bp["rv"]], "tv": [round(float(v), 4) for v in bp["tv"]]}
        if truth is not None:
            o["truth"] = [round(float(v), 2) for v in truth]
        if site:
            o["site"] = site
        if h_top is not None:
            o["h_top"] = round(float(h_top), 2)     # top marker above the mat, from its size
        if h_truth is not None:
            o["h_truth"] = float(h_truth)
            if h_truth_sigma is not None:
                o["h_truth_sigma"] = float(h_truth_sigma)
        try:
            with open(OBS_FILE, "a") as f:
                f.write(json.dumps(o) + "\n")
            if os.path.getsize(OBS_FILE) > 3_000_000:
                lines = open(OBS_FILE).read().splitlines()[-OBS_KEEP:]
                with open(OBS_FILE + ".tmp", "w") as f:
                    f.write("\n".join(lines) + "\n")
                os.replace(OBS_FILE + ".tmp", OBS_FILE)
        except OSError as e:
            print(f"[tracker] could not log: {e}")

    # ---------- teaching ----------
    def teach(self, square, mat_xy, z, n=5):
        """The jaws are centred by hand over `square` (its centre at mat_xy) with Z at z: logged
        as the truth for the TCP, then the model is refitted."""
        r = self.measure(z, n=n, log="teach", truth=mat_xy, site=square)
        if "error" in r:
            raise RuntimeError(r["error"])
        f = self.fit()
        mdl = self.model()
        return {"fitted": bool(f.get("ok")), "square": square, "z": int(z), "seen": r["markers"],
                "tcp_fix": mdl.track.get("tcp_fix"), "height_mm": round(mdl.h_at(z), 1), "fit": f,
                "offset_mm": mdl.track.get("tcp_fix"), "squares": [o.get("site") for o in self.observations()
                                                                    if o.get("truth") is not None]}

    def teach_touch(self, z, height_mm=0.0):
        """The jaw tips (open, as in the CAD) are height_mm above the mat with Z at z: 0 = they
        just touch it, otherwise the gap measured with a ruler (when they cannot reach the mat).
        It pins the height model; the pictures taken then count as well (a known height)."""
        height_mm = float(height_mm or 0.0)
        hs = 0.3 if height_mm == 0 else 0.7         # a touch is exact; a ruler reading less so
        r = self.measure(z, n=5, log="touch", site="touch", h_truth=height_mm, h_truth_sigma=hs)
        if "error" in r and "camera has moved" not in r["error"] and "board_pose" not in r["error"]:
            pos = self._pos()             # camera blind here: the touch still counts on its own
            if not any(o.get("kind") == "touch" and o["z"] == int(z) and time.time() - o["t"] < 5
                       for o in self.observations()):
                self._log_obs("touch", z, pos, {}, None, "touch", height_mm, hs)
        f = self.fit()
        return {"fitted": bool(f.get("ok")), "z": int(z), "height_mm": height_mm, "fit": f, "h0": load_track().get("h0")}

    def forget(self):
        """Stop using the pictures logged so far (a new gripper, a moved marker)."""
        t = load_track()
        t["obs_since"] = time.time()
        t["fit"] = None
        t["h0"] = None
        # what was learned from those pictures goes too (a teach at the wrong place, an old gripper)
        for k in ("tcp_fix", "marker_fix", "plate_offset", "rot", "lean", "yaw90"):
            t[k] = json.loads(json.dumps(TRACK_DEFAULTS[k]))
        t["mm_per_step"] = TRACK_DEFAULTS["mm_per_step"]
        _save(TRACK_FILE, t)

    def observations(self):
        t = load_track()
        out = []
        try:
            with open(OBS_FILE) as f:
                for line in f:
                    try:
                        o = json.loads(line)
                    except ValueError:
                        continue
                    if o.get("t", 0) >= float(t.get("obs_since") or 0):
                        out.append(o)
        except OSError:
            pass
        return out

    # ---------- fitting ----------
    def fit(self, obs=None, save=True, max_obs=900):
        """Fits the model to the logged pictures (see the module's doc). Returns a summary."""
        from scipy.optimize import least_squares
        from scipy.sparse import lil_matrix

        track = load_track()
        body = load_body(track)
        obs = self.observations() if obs is None else obs
        obs = sorted(obs, key=lambda o: o["t"])
        truths = [o for o in obs if o.get("truth") is not None or o.get("h_truth") is not None]
        obs = [o for o in obs if o.get("truth") is None and o.get("h_truth") is None][-max_obs:] + truths[-50:]
        base = Model(body, track)
        if not obs:
            return {"ok": False, "why": "no pictures logged yet"}
        self.cfg = __import__("vision_correct").load()
        poses, pose_of_obs = self._obs_poses(obs)
        known = {i: r for i, r in base.role_of.items()}
        roles_all = [m["name"] for m in body["markers"]]
        # markers with an ID in the CAD body sit on their CAD plates; the others (the extender,
        # its ID set or learned) were stuck on by hand: where they really are is measured below,
        # so they stay out of the first fit (at a wrong place they would twist the whole model)
        cad_roles = {m["name"] for m in body["markers"] if m.get("id") is not None}
        hand = {i: r for i, r in known.items() if r not in cad_roles}
        known = {i: r for i, r in known.items() if r in cad_roles}

        def run(role_of, k, warm=None):
            pairs = []                      # (obs index, role index, u, v)
            roles = sorted({r for r in role_of.values()})
            for j, o in enumerate(obs):
                for i, uv in o["px"].items():
                    r = role_of.get(int(i))
                    if r is not None:
                        pairs.append((j, roles.index(r), uv[0], uv[1]))
            if not pairs:
                return None
            used = sorted({p[0] for p in pairs} | {j for j, o in enumerate(obs) if o.get("truth") is not None})
            sites, site_of = {}, {}
            for j in used:
                o = obs[j]
                key = tuple(o["steps"]) if o.get("steps") else ("obs", j)
                site_of[j] = sites.setdefault(key, len(sites))
            extra = [r for r in roles if r != "top"]
            NG = 9                          # rot 3, h0, mps, lean 2, tcp_fix 2
            nfix = 2 * len(extra)           # plates: placed by the CAD, the sticker may sit off on its face
            basis = {}
            for r in extra:
                n = mat3(next(m["normal"] for m in body["markers"] if m["name"] == r))
                a = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < 0.9 else np.cross(n, [1.0, 0, 0])
                a /= np.linalg.norm(a)
                basis[r] = np.float64([a, np.cross(n, a)])
            NP = NG + nfix + 2 * len(sites)
            B = np.float64([mat3(next(m["centre"] for m in body["markers"] if m["name"] == r)) for r in roles])
            P = np.float64(pairs)
            pj, pr, U = P[:, 0].astype(int), P[:, 1].astype(int), P[:, 2:4]
            ps = np.int64([site_of[j] for j in pj])
            Z = np.float64([obs[j]["z"] for j in range(len(obs))])
            tj = [j for j in used if obs[j].get("truth") is not None]
            hj = [j for j, o in enumerate(obs) if o.get("h_truth") is not None]
            HZ = np.float64([[obs[j]["z"], obs[j]["h_truth"], obs[j].get("h_truth_sigma") or 0.3]
                             for j in hj]).reshape(-1, 3)
            T = np.float64([obs[j]["truth"] for j in tj]).reshape(-1, 2)
            # top marker heights from its size: they pin h0 against the mat (no touch, no ruler)
            top_c = next((m["centre"] for m in body["markers"] if m["name"] == "top"), None)
            gj = [j for j, o in enumerate(obs) if o.get("h_top") is not None] if top_c is not None else []
            GZ = np.float64([[obs[j]["z"], obs[j]["h_top"]] for j in gj]).reshape(-1, 2)
            top_h = float(top_c[2]) if top_c is not None else 0.0
            g_sig = float(track.get("top_h_sigma") or 2.0)
            ts = np.int64([site_of[j] for j in tj])
            sp = float(track.get("px_sigma") or 0.5)
            h0p = float(track.get("h0_prior") or 125.0)
            mps0 = 1 / float(track.get("z_steps_per_mm") or 100.0)
            mps_sig = float(track.get("z_spm_sigma") or 0.15)
            Rz = rz90(k)

            def unpack(x):
                rot, h0, mps, lean, tfix = x[0:3], x[3], x[4], x[5:7], x[7:9]
                fix = np.zeros((len(roles), 3))
                for e, r in enumerate(extra):
                    fix[roles.index(r)] = x[NG + 2 * e: NG + 2 * e + 2] @ basis[r]
                q = x[NG + nfix:].reshape(-1, 2)
                return rot, h0, mps, lean, tfix, fix, q

            def resid(x):
                rot, h0, mps, lean, tfix, fix, q = unpack(x)
                R = cv2.Rodrigues(rot.reshape(3, 1))[0] @ Rz
                z = Z[pj]
                tcp = np.c_[q[ps] + np.outer(z, lean), -(h0 - mps * z)]
                Pm = tcp + (B[pr] + fix[pr]) @ R.T
                r_px = ((self._project_obs(Pm, pose_of_obs[pj], poses) - U) / sp).ravel()
                zt = Z[tj] if tj else np.zeros(0)
                r_t = ((q[ts] + np.outer(zt, lean) + tfix - T) / 0.5).ravel() if tj else np.zeros(0)
                pri = np.r_[rot / 0.05, (h0 - h0p) / 40.0, (mps - mps0) / (mps_sig * mps0), lean * 3000 / 5.0,
                            tfix / 30.0, (x[NG:NG + nfix] / 0.7) if nfix else []]
                r_h = (h0 - mps * HZ[:, 0] - HZ[:, 1]) / HZ[:, 2]
                r_g = (h0 - mps * GZ[:, 0] + top_h - GZ[:, 1]) / g_sig
                return np.r_[r_px, r_t, r_h, r_g, pri]

            # start values
            x0 = np.zeros(NP)
            x0[3], x0[4] = h0p, mps0
            if warm is not None and len(warm) == NG:
                x0[:NG] = warm
            R0 = attitude(x0[0:3], k)
            q0 = np.zeros((len(sites), 2))
            done = set()
            for (j, ri, u, v) in pairs:
                s = site_of[j]
                if s in done:
                    continue
                done.add(s)
                Vr = R0 @ B[ri]
                h = x0[3] - x0[4] * obs[j]["z"] - Vr[2]
                q0[s] = self.hit((u, v), h, poses[pose_of_obs[j]]) - Vr[:2]
            for j in tj:
                if site_of[j] not in done:
                    q0[site_of[j]] = obs[j]["truth"]
            x0[NG + nfix:] = q0.ravel()

            nres = len(resid(x0))
            S = lil_matrix((nres, NP), dtype=int)
            for row in range(len(pairs)):
                for c in range(2):
                    rr = 2 * row + c
                    S[rr, :NG] = 1
                    e = roles[pr[row]]
                    if e in extra:
                        a = NG + 2 * extra.index(e)
                        S[rr, a:a + 2] = 1
                    S[rr, NG + nfix + 2 * ps[row]: NG + nfix + 2 * ps[row] + 2] = 1
            off = 2 * len(pairs)
            for n_, s in enumerate(ts):
                for c in range(2):
                    S[off + 2 * n_ + c, 5:9] = 1
                    S[off + 2 * n_ + c, NG + nfix + 2 * s: NG + nfix + 2 * s + 2] = 1
            off += 2 * len(ts)
            for n_ in range(len(hj)):
                S[off + n_, 3:5] = 1
            off += len(hj)
            for n_ in range(len(gj)):
                S[off + n_, 3:5] = 1
            off += len(gj)
            pri_cols = list(range(NG)) + list(range(NG, NG + nfix))
            for c, col in enumerate(pri_cols):
                S[off + c, col] = 1
            sol = least_squares(resid, x0, jac_sparsity=S, loss="soft_l1", f_scale=2.0, x_scale="jac",
                                max_nfev=200)
            return {"sol": sol, "unpack": unpack, "basis": basis, "roles": roles, "extra": extra, "pairs": pairs, "pj": pj,
                    "pr": pr, "ps": ps, "sites": sites, "site_of": site_of, "n_truth": len(tj), "n_touch": len(hj), "n_top": len(gj), "NG": NG,
                    "nfix": nfix, "k": k, "B": B, "Z": Z, "U": U, "role_of": role_of, "used": used}

        multi = any(sum(int(i) in known for i in o["px"]) >= 2 for o in obs)
        ks = [0, 1, 2, 3] if multi else [int(track.get("yaw90") or 0)]
        best = None
        for k in ks:
            r = run(known, k)
            if r is not None and (best is None or r["sol"].cost < best["sol"].cost):
                best = r
        touches = [o for o in obs if o.get("h_truth") is not None]
        if best is None and touches:
            mps = float(track.get("mm_per_step") or 0.01)
            h0 = float(np.mean([o["h_truth"] + mps * o["z"] for o in touches]))
            if save:
                t = load_track()
                t["h0"] = round(h0, 3)
                t["fit"] = {"ok": False, "t": time.time(), "n_obs": 0, "n_touch": len(touches), "h0_mm": round(h0, 2),
                            "why": "only the touch so far: run the model sweep next"}
                _save(TRACK_FILE, t)
            return load_track()["fit"] if save else {"ok": False, "h0_mm": h0}
        if best is None:
            seen = sorted({int(i) for o in obs for i in o["px"]})
            return {"ok": False, "why": "no known gripper marker in the logged pictures" +
                                        (f" (IDs seen: {seen}; set the IDs in gripper_track.json)" if seen else "")}

        # the hand-stuck markers (the extender): find where each really is - one fixed 3D offset
        # from its CAD plate that puts it on its detections in every picture - then fit with it.
        # Its ID is the one already set, else learned: the unknown marker that offset explains.
        learned, offsets, moves, found = {}, {}, {}, False
        free = [r for r in roles_all if r not in cad_roles]
        cands = {}
        for j, o in enumerate(obs):
            for i, uv in o["px"].items():
                i = int(i)
                if i not in known and i not in BOARD_IDS:
                    cands.setdefault(i, []).append((j, np.float64(uv)))
        if free and cands:
            rot, h0, mps, lean, tfix, fix, q = best["unpack"](best["sol"].x)
            R = attitude(rot, best["k"])
            for role in free:
                b = mat3(next(m["centre"] for m in body["markers"] if m["name"] == role))
                ids_try = [i for i, r in hand.items() if r == role] or list(cands)
                scores = []
                for i in ids_try:
                    A, y = [], []
                    for j, uv in cands.get(i, []):
                        if j not in best["site_of"]:
                            continue
                        z = obs[j]["z"]
                        P = np.r_[q[best["site_of"][j]] + z * lean, -(h0 - mps * z)] + R @ b
                        pz = poses[pose_of_obs[j]]
                        p0 = self.project(P, pz)[0]
                        A.append(np.c_[[self.project(P + R @ d, pz)[0] - p0 for d in np.eye(3)]].T)
                        y.append(uv - p0)
                    if len(A) < 5:
                        continue
                    A, y = np.vstack(A), np.concatenate(y)
                    res0 = float(np.median(np.linalg.norm(y.reshape(-1, 2), axis=1)))   # at its CAD place
                    d3 = np.linalg.lstsq(A, y, rcond=None)[0]                          # moved to fit
                    res = float(np.median(np.linalg.norm((y - A @ d3).reshape(-1, 2), axis=1)))
                    ok_cad, ok_off = res0 < 15.0, res < 4.0 and np.linalg.norm(d3) < 40.0
                    if ok_cad or ok_off:
                        scores.append((min(res0 if ok_cad else 1e9, res if ok_off else 1e9), i,
                                       None if res0 < 6.0 or not ok_off else d3))
                if scores:
                    sc, i, d3 = min(scores, key=lambda s_: s_[0])
                    if i not in hand:
                        learned[role] = i
                    known[i] = role
                    cands.pop(i, None)
                    found = True
                    if d3 is not None:
                        moves[role] = d3 * np.float64([1, 1, -1])              # -> mat (x, y, h)
            if found:
                warm = best["sol"].x[:best["NG"]]
                best = run(known, best["k"], warm=warm)                     # at the CAD places
                if moves:
                    # or moved to where the pictures put them. The CAD place wins unless it needs an
                    # impossible twist of the gripper (> 14 deg: a moved marker at its CAD place only
                    # fits that way) or fits clearly worse; a free offset alone always fits a bit
                    # better, as it also soaks up the height error where the height is loose
                    keep = {m["name"]: list(m["centre"]) for m in body["markers"]}
                    for m in body["markers"]:
                        if m["name"] in moves:
                            m["centre"] = [round(float(c) + float(v), 3) for c, v in zip(m["centre"], moves[m["name"]])]
                    alt = run(known, best["k"], warm=warm)

                    def judge(r_):                  # (attitude angle rad, marker RMS px)
                        x_ = r_["sol"].x
                        e_ = r_["sol"].fun[:2 * len(r_["pairs"])] * float(track.get("px_sigma") or 0.5)
                        return float(np.linalg.norm(x_[0:3])), float(np.sqrt(np.mean(e_ ** 2) * 2))
                    a_cad, rms_cad = judge(best)
                    if alt is not None and (a_cad > 0.25 or rms_cad > judge(alt)[1] + 1.0):
                        best = alt
                        for role, dm in moves.items():
                            old = np.float64((track.get("plate_offset") or {}).get(role) or [0, 0, 0])
                            offsets[role] = [round(float(v), 3) for v in old + dm]
                    else:
                        for m in body["markers"]:
                            m["centre"] = keep[m["name"]]

        sol, unpack = best["sol"], best["unpack"]
        rot, h0, mps, lean, tfix, fix, q = unpack(sol.x)
        r_all = sol.fun
        npx = 2 * len(best["pairs"])
        e = (r_all[:npx] * float(track.get("px_sigma") or 0.5)).reshape(-1, 2)
        en = np.linalg.norm(e, axis=1)
        per_role = {r: round(float(np.sqrt(np.mean(en[best["pr"] == best["roles"].index(r)] ** 2))), 2)
                    for r in best["roles"] if np.any(best["pr"] == best["roles"].index(r))}
        # uncertainty of h0 and mm_per_step
        try:
            J = sol.jac.toarray() if hasattr(sol.jac, "toarray") else sol.jac
            cov = np.linalg.pinv(J.T @ J)
            hs_cov = cov[3:5, 3:5]
            h0_std = float(math.sqrt(max(0.0, hs_cov[0, 0])))
            mps_std = float(math.sqrt(max(0.0, hs_cov[1, 1])))
            tf_std = [float(math.sqrt(max(0.0, cov[7 + i, 7 + i]))) for i in (0, 1)]
        except Exception:
            hs_cov, h0_std, mps_std, tf_std = None, float("nan"), float("nan"), [float("nan")] * 2
        zs = sorted({obs[j]["z"] for j in best["used"]})
        sites_multi_z = 0
        by_site = {}
        for j in best["used"]:
            by_site.setdefault(best["site_of"][j], set()).add(obs[j]["z"])
        sites_multi_z = sum(1 for v in by_site.values() if len(v) > 1 and max(v) - min(v) > 500)
        n_multi = sum(1 for j in set(best["pj"].tolist()) if (best["pj"] == j).sum() >= 2)
        rms = float(np.sqrt(np.mean(en ** 2))) if len(en) else float("nan")
        # how well the jaw height is known where it was calibrated: with one Z level h0 and the Z
        # scale trade off against each other, but their combination at that Z can still be exact
        z_work = float(np.median([obs[j]["z"] for j in best["used"]])) if best["used"] else 0.0
        if hs_cov is not None:
            jz = np.float64([1.0, -z_work])
            hz_std = float(math.sqrt(max(0.0, jz @ hs_cov @ jz)))
        else:
            hz_std = float("nan")
        h_std = h0_std if sites_multi_z > 0 else hz_std
        ok = bool(h_std < 2.0 and rms < 2.5)
        summary = {
            "ok": ok, "t": time.time(), "n_obs": len(best["used"]), "n_sites": len(best["sites"]),
            "n_truth": best["n_truth"], "n_touch": best["n_touch"], "multi_marker_pictures": n_multi, "sites_multi_z": sites_multi_z,
            "multi_z": sites_multi_z > 0, "z_range": [int(zs[0]), int(zs[-1])] if zs else None,
            "rms_px": round(rms, 2), "worst_px": round(float(en.max()), 2) if len(en) else None,
            "rms_px_by_marker": per_role, "yaw90": int(best["k"]),
            "h0_mm": round(float(h0), 2), "mm_per_step": round(float(mps), 6), "h0_std_mm": round(h0_std, 2), "mm_per_step_std": mps_std,
            "tcp_fix_std_mm": [round(v, 2) for v in tf_std],
            "z_work": int(round(z_work)), "h_at_z_work_mm": round(float(h0 - mps * z_work), 2),
            "h_at_z_work_std_mm": round(hz_std, 2),
            "tilt_deg": round(math.degrees(float(np.linalg.norm(rot))), 2),
            "learned_ids": learned, "plate_offset": offsets, "hs_cov": None if hs_cov is None else np.round(hs_cov, 10).tolist(),
        }
        if not ok:
            nxt = ("run the model sweep" if best["n_touch"] else
                   "run the camera calibration again with more heights (the parallax between "
                   "heights pins the jaw height)")
            summary["why"] = (f"the height is not pinned down yet (+-{h_std:.1f} mm): {nxt}"
                              if not h_std < 2.0 else f"the markers do not agree ({rms:.1f} px RMS)")
        if save:
            t = load_track()
            t.update({"yaw90": int(best["k"]), "rot": [round(float(v), 6) for v in rot],
                      "h0": round(float(h0), 3) if (min(h0_std, hz_std if hz_std == hz_std else 99) < 10 or best["n_touch"]) else None,
                      "mm_per_step": round(float(mps), 7), "lean": [round(float(v), 7) for v in lean],
                      "tcp_fix": [round(float(v), 3) for v in tfix] if best["n_truth"] else (t.get("tcp_fix") or [0, 0]),
                      "marker_fix": {r: [round(float(v), 3) for v in fix[best["roles"].index(r)] * np.float64([1, 1, -1])]
                                     for r in best["extra"]},
                      "h_sigma": round(max(0.2, rms * 0.3), 2), "fit": summary})
            ids = dict(t.get("ids") or {})
            ids.update(learned)
            t["ids"] = ids
            po = dict(t.get("plate_offset") or {})
            po.update(offsets)
            t["plate_offset"] = po
            _save(TRACK_FILE, t)
        self.last_fit = summary
        return summary

    # ---------- status ----------
    def z_for_height(self, h, closed=False):
        """Z steps that put the jaw tips h mm above the mat (None before a fit). The model's
        TCP is the open jaw tips; closed ones reach closed_extra_mm lower."""
        t = load_track()
        if t.get("h0") is None:
            return None
        h0 = float(t["h0"]) - (float(t.get("closed_extra_mm") or 0.0) if closed else 0.0)
        return int(round((h0 - float(h)) / float(t["mm_per_step"])))

    def status(self):
        c = __import__("vision_correct").load()
        t = load_track()
        try:
            b = load_body()
            mdl = Model(b, t)
            markers = [{"role": m["name"], "id": mdl.ids.get(m["name"]), "centre": m["centre"],
                        "fix": (t.get("marker_fix") or {}).get(m["name"])} for m in b["markers"]]
            jaws = b.get("jaws")
        except RuntimeError:
            markers, jaws = [], None
        truths = [{"square": o.get("site"), "z": o["z"]} for o in self.observations() if o.get("truth") is not None]
        return {"model": {k: t.get(k) for k in ("h0", "mm_per_step", "lean", "tcp_fix", "yaw90", "rot")},
                "fit": t.get("fit"), "markers": markers, "jaws": jaws, "board_pose": bool(c.get("board_pose")),
                "n_obs": len(self.observations()), "taught": truths,
                "z_touch": self.z_for_height(0.0), "z_touch_closed": self.z_for_height(0.0, closed=True),
                "last": self.last}
