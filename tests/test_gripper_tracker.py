"""
Offline test of gripper_tracker with a synthetic robot: the real camera calibration and mat
pose, the gripper from gripper_body.json, and a made-up "true" robot (tilt, plate errors,
Z scale, lean, TCP offset). Pictures are the true marker centres projected + noise, only for
plates facing the camera. Checks that the model sweep + two taught squares recover where
the jaws are to well under a millimetre.

    python3 tests/test_gripper_tracker.py
"""
import json
import math
import os
import sys
import tempfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import gripper_tracker as gt  # noqa: E402

rng = np.random.default_rng(7)
TMP = tempfile.mkdtemp()
gt.TRACK_FILE = os.path.join(TMP, "track.json")
gt.OBS_FILE = os.path.join(TMP, "obs.jsonl")

# ---- the "true" robot ----
TRUE = {
    "rot": np.radians([0.6, -0.4, 0.9]),      # tilt / twist of the gripper on the board
    "h0": 118.0,                              # TCP height at Z 0
    "mps": 1 / 22.4,
    "lean": np.float64([0.0004, -0.0003]),    # mm / step: 1.2 / -0.9 mm over 3000 steps
    "fix": {"back": [0.8, -0.5, 0.6], "extender": [-0.6, 0.4, -0.7], "top": [0.0, 0.0, 0.0]},
    "tcp_err": np.float64([1.2, -0.8]),       # where the real jaw centre is vs the CAD's
    "ids": {"top": 6, "back": 4, "extender": 9},
}
NOISE_PX = 0.3
# the tracker is told this robot's Z drive (the real one: 100 steps/mm at quarter steps)
gt._save(gt.TRACK_FILE, {"z_steps_per_mm": 1 / TRUE["mps"]})

body = gt.load_body()
tr = gt.GripperTracker(lambda: None)
cam_R, cam_t = tr._pose()
cam_pos = -cam_R.T @ cam_t                    # camera centre, 3D mat frame (z = -h)
W, H = tr._intrinsics()[2]


def truth_markers(tcp_xy, z):
    """{id: (u, v)} the camera sees with the jaw centre truly at tcp_xy (mat) and Z at z."""
    R = gt.attitude(TRUE["rot"], 0)
    h = TRUE["h0"] - TRUE["mps"] * z
    c = np.r_[np.float64(tcp_xy) - TRUE["tcp_err"], -h]     # where the CAD's TCP is
    out = {}
    for m in body["markers"]:
        P = c + R @ gt.mat3(np.float64(m["centre"]) + TRUE["fix"][m["name"]])
        n = R @ gt.mat3(m["normal"])
        v = cam_pos - P
        if n @ v / np.linalg.norm(v) < 0.3:   # seen too edge-on (or from behind)
            continue
        uv = tr.project(P)[0] + rng.normal(0, NOISE_PX, 2)
        if 0 <= uv[0] < W and 0 <= uv[1] < H:
            out[TRUE["ids"][m["name"]]] = uv
    return out


def sq_xy(sq):
    f, r = "abcdefgh".index(sq[0]), int(sq[1]) - 1
    return np.float64([(f + 0.5) * 50, (7 - r + 0.5) * 50])


class Fake:
    """Drives the tracker like the robot would: gantry position + pictures."""

    def __init__(self):
        self.tcp, self.z, self.steps = None, 0, (0, 0)

    def put(self, xy, z, steps):
        self.tcp, self.z, self.steps = np.float64(xy), z, steps

    def pixels_all(self, n=3, **k):
        return truth_markers(self.tcp, self.z), 0.5, None


fake = Fake()
tr.pixels_all = fake.pixels_all
tr.pos_fn = lambda: (fake.steps[0], fake.steps[1], fake.z)


def jaws_err(sq, z):
    """Measure with the jaws truly on sq's centre: error vector (mm) and the reply."""
    t = sq_xy(sq)
    fake.put(t, z, (int(t[0] * 48), int(t[1] * 48)))
    r = tr.measure(z, n=3, log=None)
    return (np.float64(r["mat"]) - t if "mat" in r else None), r


# 0) before any fit: not trusted
_, r = jaws_err("e4", 0)
print("before fit:", {k: r[k] for k in ("trusted", "markers", "h_from")})
assert r["trusted"] is False

# 1) model sweep: 6 squares, 4 Z levels, the gantry a few mm off each square
sites = ["a1", "h1", "h8", "a8", "d4", "e5"]
for sq in sites:
    t = sq_xy(sq) + rng.normal(0, 3, 2)
    steps = (int(t[0] * 48) + 7, int(t[1] * 48) - 3)
    for z in (0, 1000, 2000, 3000):
        fake.put(t + TRUE["lean"] * z, z, steps)   # a leaning Z axis moves the jaws as Z goes down
        tr.measure(z, n=3, log="sweep", site=sq)
f = tr.fit()
print("sweep fit:", json.dumps({k: f[k] for k in ("ok", "rms_px", "h0_std_mm", "yaw90", "tilt_deg",
                                                   "learned_ids", "rms_px_by_marker", "multi_marker_pictures")}))
tk = gt.load_track()
print(f"  h0 {tk['h0']:.2f} (true {TRUE['h0']}), mm/step {tk['mm_per_step']:.5f} (true {TRUE['mps']:.5f}), "
      f"lean {np.round(tk['lean'], 6).tolist()} (true {TRUE['lean'].tolist()})")
assert tk["ids"].get("extender") == 9, "extender ID not learned"

# 2a) the open jaws lowered until they touch the mat (pins the height)
z_touch = int(round(TRUE["h0"] / TRUE["mps"])) + int(rng.integers(-4, 5))   # +- a few steps by hand
t = sq_xy("e4")
fake.put(t + TRUE["lean"] * z_touch, z_touch, (int(t[0] * 48), int(t[1] * 48)))   # lowered over e4
res = tr.teach_touch(z_touch)
tk = gt.load_track()
print(f"after touch at Z {z_touch}: ok {res['fitted']}, h0 {tk['h0']:.2f} (true {TRUE['h0']}), "
      f"mm/step {tk['mm_per_step']:.5f} (true {TRUE['mps']:.5f}), tilt {res['fit']['tilt_deg']} deg")
assert abs(tk["h0"] - TRUE["h0"]) < 1.0

# 2b) two squares taught by hand (jaws centred by eye, +-0.3 mm) at the pick height
for sq in ("a1", "h8"):
    t = sq_xy(sq)
    fake.put(t + rng.normal(0, 0.3, 2), 3000, (int(t[0] * 50), int(t[1] * 50)))
    res = tr.teach(sq, t, 3000)
print("after teaching a1 + h8: tcp_fix", res["tcp_fix"], "(true", TRUE["tcp_err"].tolist(), ")")

# 3) accuracy over the board at several heights
errs, rows = [], []
for z in (0, 1500, 3000, 3600):
    for sq in ("a1", "b2", "c7", "d4", "e5", "f3", "g6", "h1", "h8", "a8"):
        e, r = jaws_err(sq, z)
        errs.append(np.linalg.norm(e))
        rows.append((sq, z, round(float(np.linalg.norm(e)), 2), r["markers"], r["h_from"], r["trusted"]))
errs = np.float64(errs)
for row in rows[::4]:
    print("  ", row)
print(f"TCP error over {len(errs)} checks: mean {errs.mean():.2f} mm, worst {errs.max():.2f} mm")
assert errs.max() < 1.0, "too far off"   # includes +-0.3 mm hand-centring noise
assert all(r[5] for r in rows if r[1] <= 3600)
print("OK")


# 4) the picture path: render the plates into a camera picture (with lens distortion) and let
#    the real detector find them; centres must match the projected truth
def render(tcp_xy, z):
    K, D, (w, h) = tr._intrinsics()
    img = np.full((h, w), 170, np.uint8)
    R = gt.attitude(TRUE["rot"], 0)
    hh = TRUE["h0"] - TRUE["mps"] * z
    c = np.r_[np.float64(tcp_xy) - TRUE["tcp_err"], -hh]
    rv = cv2.Rodrigues(cam_R)[0]
    want = {}
    for m in body["markers"]:
        n = R @ gt.mat3(m["normal"])
        P = c + R @ gt.mat3(np.float64(m["centre"]) + TRUE["fix"][m["name"]])
        if n @ (cam_pos - P) / np.linalg.norm(cam_pos - P) < 0.3:
            continue
        a = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < 0.9 else np.float64([1.0, 0, 0])
        a /= np.linalg.norm(a)
        b = np.cross(a, n)                         # a x b = -n: not mirrored seen from the front
        s = m["plate_mm"] / 2                      # the plate: marker + one-cell white border
        quad = np.float64([P - s * a - s * b, P + s * a - s * b, P + s * a + s * b, P - s * a + s * b])
        pts = []
        for q in quad:                             # sample the edges so distortion bends them
            pts.append(cv2.projectPoints(q.reshape(1, 3), rv, cam_t, K, D)[0].reshape(2))
        mid = TRUE["ids"][m["name"]]
        tex = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
        tex = tex(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), mid, 600)
        tex = cv2.copyMakeBorder(tex, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)
        Hm = cv2.getPerspectiveTransform(np.float32([[0, 0], [800, 0], [800, 800], [0, 800]]), np.float32(pts))
        warped = cv2.warpPerspective(tex, Hm, (w, h), flags=cv2.INTER_AREA, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(tex, 255), Hm, (w, h), flags=cv2.INTER_NEAREST)
        img[mask > 0] = warped[mask > 0]
        want[mid] = tr.project(P)[0]
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), want


worst = 0.0
for sq, z in (("h8", 3000), ("e4", 1500), ("a1", 0), ("h1", 3000)):
    img, want = render(sq_xy(sq), z)
    got = tr._look_all(img)
    for i, uv in want.items():
        assert i in got, f"ID {i} not detected at {sq} Z {z}"
        worst = max(worst, float(np.linalg.norm(got[i] - uv)))
print(f"rendered pictures: every plate facing the camera detected, centres within {worst:.2f} px")
assert worst < 0.8
print("OK (pictures)")
