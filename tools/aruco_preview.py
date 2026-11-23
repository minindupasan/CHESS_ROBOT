"""
Live ArUco preview with detailed annotation (any camera, any picture).

    python3 tools/aruco_preview.py                      # camera 0, DICT_4X4_50
    python3 tools/aruco_preview.py --camera 1
    python3 tools/aruco_preview.py --dict 5X5_100       # another marker family
    python3 tools/aruco_preview.py --size 22            # printed marker side in mm -> full 3D pose
    python3 tools/aruco_preview.py --size 22 --calib cam.npz   # with a proper camera calibration
    python3 tools/aruco_preview.py --file shot.jpg      # a picture or video instead of the camera
    python3 tools/aruco_preview.py --scale 1            # no upscaling (faster; only for markers > ~30 px)

For every marker it draws:
  * the outline, with corner 0 (the marker's own top-left) as a filled dot
    and corners 1..3 numbered, so you can see which way the marker faces
  * its own x (red) and y (green) axes from the centre
  * an ID tag, plus a detail card: centre px, rotation, side length, skew, sharpness
  * with  r : candidate squares that were NOT decoded as markers (dashed grey) - if your
    marker shows up there, it's the wrong dictionary, too small, blurred or
    missing its white border
A zoomed inset of every marker is shown along the bottom.

3D pose (with --size): see aruco_pose.py. The mat is found in the picture, so the
pose is also given ON THE MAT: x/y in mm from the grid corner, the square below the
marker, height above the mat, tilt and heading relative to the board. The camera's
focal length comes from --calib, else from the mat's perspective (saved to
aruco_intrinsics.json once it settles), else --fov. Each marker gets 3D axes
(x red, y green, z blue = out of its face) and a box standing on it.
Two heights are shown: from the full pose, and "flat" (assumes the marker is
parallel to the mat - steadier for a marker on top of the gripper).
Detections must repeat at the same place in 2 of 4 frames to count; one-frame
flukes are drawn as a faint grey "ID?" and not printed.

Keys: d try every dictionary   +/- upscale (small markers)   r show/hide rejected
      p print full pose          f find the mat again          s save snapshot   q / Esc quit
"""

import argparse
import math
import os
import time

import json

import cv2
import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

import aruco_pose as AP

FONT = cv2.FONT_HERSHEY_SIMPLEX
PALETTE = [(80, 200, 255), (255, 170, 60), (120, 230, 120), (230, 120, 230), (90, 140, 255), (230, 220, 90)]


def dict_names():
    return sorted(n[5:] for n in dir(cv2.aruco) if n.startswith("DICT_"))


def make_detector(name, scale):
    key = "DICT_" + name.upper().replace("DICT_", "")
    if not hasattr(cv2.aruco, key):
        raise SystemExit(f"Unknown dictionary {name!r}. Choose from: {', '.join(dict_names())}")
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # the default minimum size (perimeter >= 3 % of the picture width) is ~10 px per side at
    # 640 px, also when upscaled; smaller "markers" are noise. Fewer bit corrections = fewer
    # false IDs from chess squares, pieces and cables.
    p.errorCorrectionRate = 0.4
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, key)), p)


def detect(det, frame, scale):
    """Detect at `scale` and, when that is above 2, also at 2: a marker can be read at one
    upscale and missed at the other (16 px markers need 3, 26 px ones read better at 2)."""
    if scale > 2:
        a, rej = _detect(det, frame, scale)
        b, _ = _detect(_detector_like(det, 2.0), frame, 2.0)
        for m in b:
            if not any(o["id"] == m["id"] and np.linalg.norm(o["center"] - m["center"]) < 0.5 * m["size"] for o in a):
                a.append(m)
        return sorted(a, key=lambda m: m["id"]), rej
    return _detect(det, frame, scale)


_second = {}


def _detector_like(det, scale):
    key = (id(det), scale)
    if key not in _second:
        _second.clear()
        _second[key] = cv2.aruco.ArucoDetector(det.getDictionary(), det.getDetectorParameters())
    return _second[key]


def _detect(det, frame, scale):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    g = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC) if scale != 1 else gray
    corners, ids, rejected = det.detectMarkers(g)
    markers = []
    for mid, c in zip([] if ids is None else ids.flatten(), corners):
        pts = c.reshape(4, 2) / scale
        sides = [float(np.linalg.norm(pts[i] - pts[(i + 1) % 4])) for i in range(4)]
        top = pts[1] - pts[0]
        x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
        roi = gray[max(y, 0):y + h, max(x, 0):x + w]
        markers.append({
            "id": int(mid), "pts": pts, "center": pts.mean(0), "sides": sides,
            "size": float(np.mean(sides)),
            "angle": math.degrees(math.atan2(top[1], top[0])),          # 0 = upright in the picture
            "skew": (max(sides) / max(min(sides), 1e-6) - 1) * 100,      # % : 0 = seen straight on
            "sharp": float(cv2.Laplacian(roi, cv2.CV_64F).var()) if roi.size else 0.0,
            "contrast": float(np.percentile(roi, 95) - np.percentile(roi, 5)) if roi.size else 0.0,
        })
    # plausibility: real markers are at least ~10 px, smaller than half the picture,
    # roughly square and have black/white contrast
    lim = 0.5 * min(gray.shape)
    markers = [m for m in markers if 10 <= m["size"] <= lim and m["skew"] < 60 and m["contrast"] > 50]
    rej = [r.reshape(4, 2) / scale for r in rejected]
    return sorted(markers, key=lambda m: m["id"]), rej


class Confirm:
    """A marker counts as confirmed once the same ID is seen at the same place in
    `need` (2) of the last `of` (4) frames; one-frame flukes stay unconfirmed (drawn grey).
    A confirmed marker that is missed for a moment is HELD (shown dimmed, last known
    place) for up to `hold` frames, so a marker read in most frames doesn't flicker."""

    def __init__(self, need=2, of=4, hold=8):
        self.need, self.of, self.hold, self.hist = need, of, hold, []
        self.tracks = []                  # confirmed markers: {"m": last marker dict, "missed": n}

    @staticmethod
    def _same(a, b):
        return a["id"] == b["id"] and np.linalg.norm(a["center"] - b["center"]) < 0.5 * max(a["size"], b["size"])

    def update(self, markers):
        self.hist = (self.hist + [[(m["id"], m["center"], m["size"]) for m in markers]])[-self.of:]
        for m in markers:
            hits = sum(any(i == m["id"] and np.linalg.norm(c - m["center"]) < 0.5 * max(sz, m["size"])
                           for i, c, sz in frame) for frame in self.hist)
            m["confirmed"] = hits >= self.need
        # follow confirmed markers; hold the ones missed this frame
        for t in self.tracks:
            t["missed"] += 1
        for m in markers:
            t = next((t for t in self.tracks if self._same(t["m"], m)), None)
            if t is not None:
                m["confirmed"] = True             # a known marker seen again counts at once
                t["m"], t["missed"] = m, 0
            elif m["confirmed"]:
                self.tracks.append({"m": m, "missed": 0})
        self.tracks = [t for t in self.tracks if t["missed"] <= self.hold]
        held = []
        for t in self.tracks:
            if t["missed"] > 0:
                h = dict(t["m"], held=True, confirmed=True)
                h.pop("pose", None)
                held.append(h)
        return sorted(markers + held, key=lambda m: m["id"])


# ---------------------------------------------------------------- drawing (at 2x for smooth text)

def label(img, txt, org, colour, scale=0.5, bg=(25, 25, 25), pad=4):
    (tw, th), base = cv2.getTextSize(txt, FONT, scale, 1)
    x, y = int(org[0]), int(org[1])
    cv2.rectangle(img, (x - pad, y - th - pad), (x + tw + pad, y + base + pad // 2), bg, -1, cv2.LINE_AA)
    cv2.putText(img, txt, (x, y), FONT, scale, colour, 1, cv2.LINE_AA)
    return th + base + pad * 2


def dashed_poly(img, pts, colour, dash=6):
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        n = max(int(np.linalg.norm(b - a) / dash), 1)
        for k in range(0, n, 2):
            p, q = a + (b - a) * k / n, a + (b - a) * min(k + 1, n) / n
            cv2.line(img, tuple(np.int32(p)), tuple(np.int32(q)), colour, 1, cv2.LINE_AA)


def render(frame, markers, rejected, show_rej, info, mm_per_side, intr=None, mat_corners=None, names=None):
    S = 2
    img = cv2.resize(frame, None, fx=S, fy=S, interpolation=cv2.INTER_LINEAR)
    dim = (img * 0.55).astype(np.uint8)                      # dim the picture, markers stay bright
    mask = np.zeros(img.shape[:2], np.uint8)
    for m in markers:
        cv2.fillConvexPoly(mask, np.int32(m["pts"] * S), 255, cv2.LINE_AA)
    mask = cv2.dilate(mask, np.ones((9, 9), np.uint8))
    img = np.where(mask[..., None] > 0, img, dim) if markers else img

    if mat_corners is not None:                            # the mat the pose is measured against
        cv2.polylines(img, [np.int32(np.float32(mat_corners) * S)], True, (200, 170, 60), 1, cv2.LINE_AA)
        cv2.circle(img, tuple(np.int32(np.float32(mat_corners[0]) * S)), 5, (200, 170, 60), -1, cv2.LINE_AA)
        o = np.float32(mat_corners[0]) * S                 # mat axes: x along the 12 columns, y along the 8 rows
        for k_, nm_ in ((1, "x"), (3, "y")):
            d_ = np.float32(mat_corners[k_]) * S - o
            tip = o + d_ / np.linalg.norm(d_) * 70
            cv2.arrowedLine(img, tuple(np.int32(o)), tuple(np.int32(tip)), (200, 170, 60), 2, cv2.LINE_AA, tipLength=0.2)
            cv2.putText(img, nm_, tuple(np.int32(tip + d_ / np.linalg.norm(d_) * 12 + (-4, 5))), FONT, 0.55, (200, 170, 60), 2, cv2.LINE_AA)
        label(img, "mat 0,0", o + (8, 22), (200, 170, 60), 0.4)
    if show_rej:
        for r in rejected:
            dashed_poly(img, r * S, (150, 150, 150))

    H, W = img.shape[:2]
    many = sum(m.get("confirmed", True) for m in markers) > 4
    for i, m in enumerate(markers):
        if not m.get("confirmed", True):                  # one-frame fluke: faint, no details
            dashed_poly(img, m["pts"] * S, (140, 140, 140))
            label(img, f"{m['id']}?", (m["pts"][:, 0].min() * S, m["pts"][:, 1].min() * S - 6), (200, 200, 200), 0.45)
            continue
        col = PALETTE[m["id"] % len(PALETTE)]
        if m.get("held"):                                  # missed this frame: last known place, dimmed
            col = tuple(int(v * 0.55) for v in col)
        p = m["pts"] * S
        c = m["center"] * S
        cv2.polylines(img, [np.int32(p)], True, col, 2, cv2.LINE_AA)
        cv2.circle(img, tuple(np.int32(p[0])), 6, col, -1, cv2.LINE_AA)               # corner 0
        for k in range(1, 4):
            cv2.circle(img, tuple(np.int32(p[k])), 4, col, 1, cv2.LINE_AA)
            off = (p[k] - c) / max(np.linalg.norm(p[k] - c), 1) * 14
            cv2.putText(img, str(k), tuple(np.int32(p[k] + off + (-4, 4))), FONT, 0.4, col, 1, cv2.LINE_AA)
        pz = m.get("pose")
        if pz is not None and intr is not None:
            # 3D: a box standing on the marker and its axes, projected with the camera model
            sz = mm_per_side
            hs = sz / 2
            base = np.float64([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]])
            box = np.vstack([base, base + (0, 0, sz * 0.6)])
            q = AP.project(intr, box, pz["rvec"], pz["tvec"]) * S
            for a_, b_ in [(4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]:
                cv2.line(img, tuple(np.int32(q[a_])), tuple(np.int32(q[b_])), col, 1, cv2.LINE_AA)
            ax = AP.project(intr, np.float64([[0, 0, 0], [sz, 0, 0], [0, sz, 0], [0, 0, sz]]), pz["rvec"], pz["tvec"]) * S
            for k_, ac in ((1, (60, 60, 255)), (2, (60, 220, 60)), (3, (255, 140, 40))):
                cv2.arrowedLine(img, tuple(np.int32(ax[0])), tuple(np.int32(ax[k_])), ac, 2, cv2.LINE_AA, tipLength=0.2)
        # marker axes: x = corner0->1, y = corner0->3 direction, from the centre
        half = m["size"] * S * 0.5
        ux = (p[1] - p[0]) / max(np.linalg.norm(p[1] - p[0]), 1)
        uy = (p[3] - p[0]) / max(np.linalg.norm(p[3] - p[0]), 1)
        if pz is None:
            cv2.arrowedLine(img, tuple(np.int32(c)), tuple(np.int32(c + ux * half)), (60, 60, 255), 2, cv2.LINE_AA, tipLength=0.25)
            cv2.arrowedLine(img, tuple(np.int32(c)), tuple(np.int32(c + uy * half)), (60, 220, 60), 2, cv2.LINE_AA, tipLength=0.25)
        cv2.drawMarker(img, tuple(np.int32(c)), (255, 255, 255), cv2.MARKER_CROSS, 10, 1, cv2.LINE_AA)
        # ID tag above the marker
        top = p[:, 1].min()
        label(img, f"ID {m['id']}", (p[:, 0].min(), top - 10), (20, 20, 20), 0.7, bg=col)
        # detail card beside the marker (flipped to the left near the right edge)
        lines = [f"centre {m['center'][0]:.1f}, {m['center'][1]:.1f} px",
                 f"rotation {m['angle']:+.1f} deg",
                 f"side {m['size']:.1f} px" + (f"  ({mm_per_side / m['size']:.2f} mm/px)" if mm_per_side else ""),
                 f"skew {m['skew']:.0f} %   contrast {m['contrast']:.0f}",
                 f"sharpness {m['sharp']:.0f}" + ("  (blurry)" if m["sharp"] < 100 else "")]
        if pz is not None:
            lines = pose_lines(m, pz, names) + lines[3:]
        if many:                                           # many markers: one short line each
            lines = [f"{m['size']:.0f}px {m['angle']:+.0f}deg"]
        cw = max(cv2.getTextSize(ln, FONT, 0.45, 1)[0][0] for ln in lines) + 8
        cx = p[:, 0].max() + 14
        if cx + cw > W:                                    # no room on the right: put it on the left
            cx = p[:, 0].min() - cw - 14
        cy = max(top, 30)
        for ln in lines:
            cy += label(img, ln, (cx, cy), (235, 235, 235), 0.45, bg=(30, 30, 30))

    # zoomed insets of each marker along the bottom
    for i, m in enumerate([m for m in markers if m.get("confirmed", True)][:6]):
        x, y, w, h = cv2.boundingRect(np.int32(m["pts"]))
        pad = int(m["size"] * 0.3)
        crop = frame[max(y - pad, 0):y + h + pad, max(x - pad, 0):x + w + pad]
        if crop.size == 0:
            continue
        crop = cv2.resize(crop, (120, 120), interpolation=cv2.INTER_NEAREST)
        col = PALETTE[m["id"] % len(PALETTE)]
        cv2.rectangle(crop, (0, 0), (119, 119), col, 2)
        cv2.putText(crop, str(m["id"]), (5, 18), FONT, 0.55, col, 2, cv2.LINE_AA)
        x0, y0 = 10 + i * 130, H - 130
        img[y0:y0 + 120, x0:x0 + 120] = crop

    # status bar
    bar = np.full((40, W, 3), (28, 26, 24), np.uint8)
    conf = [m for m in markers if m.get("confirmed", True)]
    ids = ", ".join(str(m["id"]) for m in conf) or "none"
    txt = f"{info['dict']}   x{info['scale']:.1f}   {len(conf)} found (IDs {ids})   rejected: {len(rejected)}   {info['fps']:.0f} fps"
    cv2.putText(bar, txt, (12, 26), FONT, 0.55, (230, 230, 230), 1, cv2.LINE_AA)
    if info.get("pose"):
        bar = np.vstack([bar, np.full((30, W, 3), (28, 26, 24), np.uint8)])
        cv2.putText(bar, "camera: " + info["pose"], (12, 60), FONT, 0.5, (190, 190, 190), 1, cv2.LINE_AA)
    cv2.circle(bar, (W - 20, 20), 8, (90, 210, 90) if conf else (60, 60, 220), -1, cv2.LINE_AA)
    return np.vstack([img, bar])


def where_on_mat(cell, names):
    c, r = cell
    if not (0 <= c < 12 and 0 <= r < 8):
        return "off the mat"
    if c < 8 and names is not None:
        return f"over {names.square_name(c, r)}"
    return f"capture slot col {c - 7} row {r + 1}" if c >= 8 else f"cell {c},{r}"


def pose_lines(m, pz, names):
    t = pz["tvec"]
    L = [f"camera xyz {t[0]:.0f}, {t[1]:.0f}, {t[2]:.0f} mm  (dist {pz['dist']:.0f})",
         f"yaw {pz['yaw']:+.1f}  pitch {pz['pitch']:+.1f}  roll {pz['roll']:+.1f} deg",
         f"fit {pz['err']:.2f} px" + ("   tilt UNSURE (mirror pose fits too)" if pz["ambiguity"] < 2 else "")]
    if "mat_xy" in pz:
        fl = pz.get("flat")
        L += [f"on mat x {pz['mat_xy'][0]:.0f}  y {pz['mat_xy'][1]:.0f} mm  {where_on_mat(pz['cell'], names)}",
              f"height {pz['height']:.0f} mm" + (f"   (flat: {fl['height']:.0f} mm at {fl['mat_xy'][0]:.0f}, {fl['mat_xy'][1]:.0f})" if fl else ""),
              f"tilt vs mat {pz['tilt_mat']:.1f} deg   heading {pz['heading']:+.1f} deg"]
    return L


def find_mat(frame):
    """Mat corners + a GridMask for square names, or (None, None)."""
    from board_vision import find_board, rotations_for
    from grid_mask import GridMask
    r = find_board(frame)
    if not r["ok"]:
        return None, None
    return r["corners"], GridMask(r["corners"], rotations_for(r["dark_corners"])[0])


INTR_FILE = "aruco_intrinsics.json"


def try_all(frame, scale):
    print("markers per dictionary:")
    hit = False
    for n in dict_names():
        ms, _ = detect(make_detector(n, scale), frame, scale)
        if ms:
            hit = True
            print(f"  {n:<14} ids {[m['id'] for m in ms]}")
    if not hit:
        print("  none in any dictionary - marker too small/blurred, or no white border around it")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--file")
    ap.add_argument("--dict", default="4X4_50")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--scale", type=float, default=3.0, help="upscale before detecting (the ~16 px gripper marker needs 3)")
    ap.add_argument("--size", type=float, help="printed marker side, mm (black square only): turns on the 3D pose")
    ap.add_argument("--calib", help="camera calibration (.npz with K, dist or OpenCV .yml)")
    ap.add_argument("--fov", type=float, default=60, help="assumed horizontal field of view if nothing better")
    ap.add_argument("--no-mat", action="store_true", help="don't look for the mat (camera-frame pose only)")
    ap.add_argument("--out", help="save one annotated picture here and quit (no window)")
    args = ap.parse_args()

    still = cv2.imread(args.file) if args.file else None
    cap = None
    if still is None:
        cap = cv2.VideoCapture(args.file if args.file else args.camera)
        if not args.file:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        if not cap.isOpened():
            raise SystemExit("Can't open the camera/file (camera permission for this terminal?)")

    scale, show_rej = args.scale, False
    det = make_detector(args.dict, scale)
    times = []
    last_ids = None
    confirm = Confirm()
    misses = 0
    intr = mat_corners = names = None
    last_mat = 0.0
    if not args.size:
        print("tip: pass --size <mm> (printed marker side) for the full 3D pose")
    while True:
        frame = still.copy() if still is not None else cap.read()[1]
        if frame is None:
            if args.file:                     # end of the video
                break
            misses += 1                       # a camera can drop a frame: retry, give up after ~3 s
            if misses > 100:
                raise SystemExit("The camera stopped sending pictures.")
            time.sleep(0.03)
            continue
        misses = 0
        markers, rej = detect(det, frame, scale)
        if still is None:
            markers = confirm.update(markers)
        if args.size:
            if intr is None:
                h_, w_ = frame.shape[:2]
                intr = AP.Intrinsics(w_, h_, args.calib, args.fov)
                if not args.calib and os.path.exists(INTR_FILE):          # focal length found earlier
                    saved = json.load(open(INTR_FILE))
                    if saved.get("size") == [w_, h_]:
                        intr.K = AP.K_from_fov(w_, h_, 60); intr.K[0, 0] = intr.K[1, 1] = saved["f"]
                        intr._fs = [saved["f"]] * 5
                        intr.source = f"saved f {saved['f']:.0f} px"
            if not args.no_mat and time.time() - last_mat > 2.0:         # the mat, now and then
                last_mat = time.time()
                mc, nm = find_mat(frame)
                if mc is not None:
                    mat_corners, names = mc, nm
                    n_before = len(intr._fs)
                    intr.update_from_mat(mc)
                    if not args.calib and len(intr._fs) > n_before and len(intr._fs) % 5 == 0:
                        json.dump({"f": intr.f, "size": [intr.w, intr.h], "n": len(intr._fs)}, open(INTR_FILE, "w"))
            mat = AP.mat_pose(mat_corners, intr) if mat_corners is not None else None
            for m in markers:
                if m.get("confirmed", True):
                    m["pose"] = AP.marker_pose(m["pts"], args.size, intr, mat)
        times = (times + [time.time()])[-20:]
        fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 2 else 0
        info = {"dict": args.dict.upper(), "scale": scale, "fps": fps}
        if intr is not None:
            info["pose"] = intr.source + ("" if mat_corners is not None else "   (mat not found: camera-frame pose only)")
            if mat_corners is not None:
                Rm, tm = AP.mat_pose(mat_corners, intr)
                C = -Rm.T @ tm
                info["pose"] += f"   lens {-C[2]:.0f} mm above the mat, over x {C[0]:.0f} y {C[1]:.0f}"
        out = render(frame, markers, rej, show_rej, info, args.size, intr, mat_corners, names)
        conf = [m for m in markers if m.get("confirmed", True)]
        ids = sorted(m["id"] for m in conf)
        if ids != last_ids:                       # print only when the confirmed set changes
            print(time.strftime("%H:%M:%S"), "markers:", ids or "none",
                  " ".join(f"| {m['id']}: {m['size']:.0f}px {m['angle']:+.0f}deg" for m in conf))
            last_ids = ids
            for m in conf:
                if m.get("pose"):
                    print(f"    ID {m['id']}: " + "\n           ".join(pose_lines(m, m["pose"], names)))
        if args.out:
            cv2.imwrite(args.out, out)
            print("saved", args.out)
            break
        cv2.imshow("ArUco preview", out)
        key = cv2.waitKey(1 if still is None else 30) & 0xFF
        if key in (ord("q"), 27):
            break
        elif key == ord("d"):
            try_all(frame, scale)
        elif key in (ord("+"), ord("=")):
            scale = min(scale + 0.5, 4.0); det = make_detector(args.dict, scale)
        elif key == ord("-"):
            scale = max(scale - 0.5, 1.0); det = make_detector(args.dict, scale)
        elif key == ord("r"):
            show_rej = not show_rej
        elif key == ord("p"):
            for m in conf:
                print(f"ID {m['id']}:", *(pose_lines(m, m["pose"], names) if m.get("pose") else ["(pass --size for the pose)"]), sep="\n    ")
        elif key == ord("f"):
            last_mat = 0.0
        elif key == ord("s"):
            os.makedirs("vision_snapshots", exist_ok=True)
            p = f"vision_snapshots/{time.strftime('%Y%m%d-%H%M%S')}_aruco"
            cv2.imwrite(p + "_raw.jpg", frame); cv2.imwrite(p + "_annotated.jpg", out)
            print("saved", p + "_*")
    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
