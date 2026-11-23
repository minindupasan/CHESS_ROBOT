"""
Camera calibration with a printed checkerboard: focal length, image centre and lens
distortion of the camera (its "intrinsics"). Needed once per camera and resolution;
it does not depend on where the camera is mounted.

Board: Checkerboard-A4-25mm-8x6.pdf = 9 x 7 squares of 25 mm = 8 x 6 inner corners
(the defaults). Print at 100 % ("actual size", not "fit to page"), measure a square
with a ruler and pass the real size with --square if it is not 25.0 mm. Glue it to
something flat and stiff (cardboard, a clipboard, a tile): a bent board ruins it.

    python3 tools/camera_calibrate.py                         # capture + calibrate, camera 0
    python3 tools/camera_calibrate.py --camera 1
    python3 tools/camera_calibrate.py --images calib_frames   # calibrate again from saved frames
    python3 tools/camera_calibrate.py --fresh                 # start a new set (old frames are moved aside)

While capturing
  Hold the board in front of the camera and keep it still for a moment: a view is
  taken automatically when the board is sharp, still and in a new place or angle.
  The hint line says where to put it next. About 20-30 views are plenty.

Keys
  space  take this view now        a  auto-capture on/off     u  undo the last view
  c      calibrate now             v  show the undistorted picture (after c)
  q/Esc  quit (calibrates first if there are new views)

Output
  camera_calib.npz   K, dist, size, rms   (python3 tools/aruco_preview.py --calib camera_calib.npz)
  camera_calib.yml   the same for OpenCV's FileStorage (camera_matrix, distortion_coefficients)
  calib_frames/      the views (full resolution PNG), report.txt, undistort_check.jpg
"""

import argparse
import glob
import math
import os
import shutil
import time

import cv2
import numpy as np

OUT_NPZ, OUT_YML = "camera_calib.npz", "camera_calib.yml"
WIN = "Camera calibration"
MIN_VIEWS = 10
GRID_X, GRID_Y = 4, 3          # coverage cells over the picture


# ---------------------------------------------------------------- detection

def board_points(cols, rows, square):
    obj = np.zeros((rows * cols, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return obj


def find_corners(gray, pattern):
    """Accurate inner corners (N x 2) on the full-resolution picture, or None.
    The sector-based detector is the most accurate (and copes with some blur);
    the classic one + sub-pixel refinement is the fallback."""
    for flags in (cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE,
                  cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE):
        ok, c = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
        if ok:
            return c.reshape(-1, 2).astype(np.float32)
    ok, c = cv2.findChessboardCorners(gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    c = c.reshape(-1, 2)
    spacing = float(np.median(np.linalg.norm(np.diff(c.reshape(pattern[1], pattern[0], 2), axis=1), axis=2)))
    win = int(np.clip(spacing / 3, 3, 15))
    c = cv2.cornerSubPix(gray, c.reshape(-1, 1, 2).astype(np.float32), (win, win), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 50, 0.001))
    return c.reshape(-1, 2)


def sharpness(gray, pattern, corners):
    """Average width of the black/white edges in px (lower = sharper) and the contrast,
    or (None, None) if OpenCV can't measure it."""
    try:
        s = cv2.estimateChessboardSharpness(gray, pattern, corners.reshape(-1, 1, 2))
        return float(s[0][0]), float(s[0][2] - s[0][1])
    except cv2.error:
        return None, None


def quick_corners(gray, pattern, width=960):
    """Fast, rough corners for the live preview (on a smaller copy), full-res coordinates."""
    k = min(1.0, width / gray.shape[1])
    small = cv2.resize(gray, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1 else gray
    ok, c = cv2.findChessboardCorners(small, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH
                                      | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
    return c.reshape(-1, 2) / k if ok else None


# ---------------------------------------------------------------- view geometry

def rough_K(w, h, hfov=75.0):
    f = (w / 2) / math.tan(math.radians(hfov) / 2)
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], np.float64)


def describe_view(corners, obj, w, h, K=None):
    """Where the board is in the picture, how big, and how it is tilted."""
    K = rough_K(w, h) if K is None else K
    ok, rvec, tvec = cv2.solvePnP(obj, corners.astype(np.float64), K, None)
    R, _ = cv2.Rodrigues(rvec)
    n = R[:, 2]
    if n[2] > 0:                                    # normal pointing at the camera
        n = -n
    tilt = math.degrees(math.acos(min(1.0, abs(n[2]))))
    hull = cv2.convexHull(corners.astype(np.float32))
    return {"centre": corners.mean(0) / [w, h], "area": float(cv2.contourArea(hull)) / (w * h),
            "tilt": tilt, "tdir": (n[0], n[1]),          # tdir: tilt direction (x, y components of the normal)
            "far_edge": _far_edge(n) if tilt >= 15 else None}


def _far_edge(n):
    """Which edge of the board is farther from the camera (depth grows along -n_xy / n_z)."""
    if abs(n[0]) >= abs(n[1]):
        return "right" if n[0] > 0 else "left"
    return "bottom" if n[1] > 0 else "top"


def novelty(d, views):
    """Distance from the nearest view taken so far (> 1 = new enough)."""
    if not views:
        return 99.0
    tv = np.array(d["tdir"]) * d["tilt"]
    best = 99.0
    for v in views:
        dc = np.linalg.norm(d["centre"] - v["centre"]) / 0.15
        da = abs(math.log(max(d["area"], 1e-4) / max(v["area"], 1e-4))) / 0.5
        dt = np.linalg.norm(tv - np.array(v["tdir"]) * v["tilt"]) / 12.0
        best = min(best, math.sqrt(dc * dc + da * da + dt * dt))
    return best


def coverage(views, w, h):
    """Corners seen in each cell of a GRID_X x GRID_Y grid over the picture."""
    cnt = np.zeros((GRID_Y, GRID_X), int)
    for v in views:
        c = v["corners"]
        gx = np.clip((c[:, 0] / w * GRID_X).astype(int), 0, GRID_X - 1)
        gy = np.clip((c[:, 1] / h * GRID_Y).astype(int), 0, GRID_Y - 1)
        np.add.at(cnt, (gy, gx), 1)
    return cnt


CELL_NAMES = {(0, 0): "top-left corner", (0, GRID_X - 1): "top-right corner",
              (GRID_Y - 1, 0): "bottom-left corner", (GRID_Y - 1, GRID_X - 1): "bottom-right corner"}


def cell_name(r, c):
    if (r, c) in CELL_NAMES:
        return CELL_NAMES[(r, c)]
    v = "top" if r == 0 else "bottom" if r == GRID_Y - 1 else "middle"
    hz = "left" if c == 0 else "right" if c == GRID_X - 1 else "centre"
    return f"{v} {hz}" if v != "middle" else f"{hz} edge" if hz != "centre" else "centre"


def next_hint(views, w, h):
    n = len(views)
    if n < 3:
        return "Hold the board facing the camera, 30-50 cm from the lens, by its white margin. Keep still."
    cov = coverage(views, w, h)
    empty = [(r, c) for r in range(GRID_Y) for c in range(GRID_X) if cov[r, c] == 0]
    if empty:
        corners_first = sorted(empty, key=lambda rc: (rc not in CELL_NAMES, rc))
        return f"Move the board into the {cell_name(*corners_first[0])} of the picture (right up to the edge)."
    dirs = {"left": 0, "right": 0, "top": 0, "bottom": 0}
    for v in views:
        if v["tilt"] >= 20 and v["far_edge"]:
            dirs[v["far_edge"]] += 1
    lacking = [k for k, c in dirs.items() if c < 2]
    if lacking:
        return f"Tilt the board 30-45 deg: turn its {lacking[0]} edge away from the camera."
    if max(v["area"] for v in views) < 0.12:
        return "Bring the board closer to the lens (about 30 cm) for a few views."
    if n < 20:
        return f"Good. Keep going: new places and angles ({n} / ~20 views)."
    return "Enough views. Press c to calibrate (more views in new places still help a little)."


# ---------------------------------------------------------------- calibration

def calibrate(views, obj, size, free_k3=False, log=print):
    """views: list of dicts with 'name' and 'corners'. Drops bad views one at a time.
    Returns a result dict or None."""
    used = list(views)
    flags = 0 if free_k3 else cv2.CALIB_FIX_K3
    crit = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-10)
    dropped = []
    while True:
        objs = [obj] * len(used)
        imgs = [v["corners"].reshape(-1, 1, 2).astype(np.float32) for v in used]
        rms, K, dist, rvecs, tvecs, std_in, _, per_view = cv2.calibrateCameraExtended(
            objs, imgs, size, None, None, flags=flags, criteria=crit)
        per_view = per_view.ravel()
        worst = int(np.argmax(per_view))
        med = float(np.median(per_view))
        if per_view[worst] > max(3 * med, 1.0) and len(used) > MIN_VIEWS:
            dropped.append((used[worst]["name"], float(per_view[worst])))
            log(f"  dropping {used[worst]['name']} (error {per_view[worst]:.2f} px vs median {med:.2f})")
            used.pop(worst)
            continue
        break
    return {"rms": float(rms), "K": K, "dist": dist.ravel(), "std": std_in.ravel(), "rvecs": rvecs,
            "tvecs": tvecs, "per_view": per_view, "used": used, "dropped": dropped, "size": size,
            "free_k3": free_k3}


def report(res, views_all, obj, n_files):
    w, h = res["size"]
    K, dist, std = res["K"], res["dist"], res["std"]
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    used = res["used"]
    lines = []
    add = lines.append
    add(f"Camera calibration, {time.strftime('%Y-%m-%d %H:%M')}, picture {w} x {h}")
    add(f"views: {len(used)} used, {len(res['dropped'])} dropped as bad, {n_files} pictures in total")
    add(f"reprojection error: {res['rms']:.3f} px RMS (per view: median {np.median(res['per_view']):.3f}, worst {res['per_view'].max():.3f})")
    add(f"focal length: fx {fx:.1f} +- {std[0]:.1f}   fy {fy:.1f} +- {std[1]:.1f} px")
    add(f"image centre: cx {cx:.1f} +- {std[2]:.1f}   cy {cy:.1f} +- {std[3]:.1f} px   (picture centre {w / 2:.0f}, {h / 2:.0f})")
    add(f"field of view: {math.degrees(2 * math.atan(w / 2 / fx)):.1f} x {math.degrees(2 * math.atan(h / 2 / fy)):.1f} deg")
    add("distortion k1 k2 p1 p2 k3: " + " ".join(f"{d:+.5f}" for d in dist[:5]))
    corner = np.float64([[[0, 0]], [[w - 1, 0]], [[w - 1, h - 1]], [[0, h - 1]]])
    und = cv2.undistortPoints(corner, K, dist, P=K).reshape(-1, 2)
    shift = np.linalg.norm(und - corner.reshape(-1, 2), axis=1)
    add(f"lens distortion moves the picture corners by {shift.mean():.1f} px")
    cov = coverage(used, w, h)
    covered = (cov > 0).mean()
    add(f"picture coverage: {covered * 100:.0f} % of {GRID_X * GRID_Y} cells have corners")
    for r in range(GRID_Y):
        add("    " + " ".join(f"{c:5d}" for c in cov[r]))
    tilts = [describe_view(v["corners"], obj, w, h, K)["tilt"] for v in used]
    add(f"board tilt: {min(tilts):.0f} to {max(tilts):.0f} deg ({sum(t >= 20 for t in tilts)} views at 20 deg or more)")

    # verdict
    problems = []
    if res["rms"] > 1.0:
        problems.append("reprojection error over 1 px: blurry views, a bent board, or the wrong --square / pattern")
    elif res["rms"] > 0.6:
        problems.append("reprojection error a bit high (0.6-1 px): check the board is flat, avoid motion blur")
    if std[0] / fx > 0.005:
        problems.append(f"focal length uncertain (+-{std[0] / fx * 100:.1f} %): add tilted views (30-45 deg)")
    if max(std[2], std[3]) > 0.01 * w:
        problems.append("image centre uncertain: add tilted views in all four directions")
    if covered < 0.75:
        problems.append("the board never reached parts of the picture: add views near the edges and corners")
    if len(used) < 12:
        problems.append("few views: aim for 20 or more")
    if max(tilts) < 25:
        problems.append("hardly any tilted views: tilt the board 30-45 deg in several directions")
    if abs(fx / fy - 1) > 0.02:
        problems.append(f"fx and fy differ by {abs(fx / fy - 1) * 100:.1f} %: unusual for a webcam, check the square size and that the board is flat")
    add("")
    if problems:
        add("NEEDS WORK:")
        lines.extend("  - " + p for p in problems)
    else:
        add("GOOD: this calibration can be used.")
    return "\n".join(lines), not problems


def save(res, board_desc):
    w, h = res["size"]
    np.savez(OUT_NPZ, K=res["K"], dist=res["dist"], size=np.int32([w, h]), rms=res["rms"],
             n_views=len(res["used"]), board=board_desc, date=time.strftime("%Y-%m-%d %H:%M"))
    fs = cv2.FileStorage(OUT_YML, cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", int(w))
    fs.write("image_height", int(h))
    fs.write("camera_matrix", res["K"])
    fs.write("distortion_coefficients", res["dist"].reshape(1, -1))
    fs.write("rms", float(res["rms"]))
    fs.write("board", board_desc)
    fs.release()


def undistort_check(res, frame, path):
    """Original | undistorted, side by side, with straight guide lines."""
    und = cv2.undistort(frame, res["K"], res["dist"])
    both = np.hstack([frame, und])
    h, w = frame.shape[:2]
    for x in range(0, 2 * w, max(1, w // 8)):
        cv2.line(both, (x, 0), (x, h), (0, 200, 255), 1)
    for y in range(0, h, max(1, h // 6)):
        cv2.line(both, (0, y), (2 * w, y), (0, 200, 255), 1)
    k = min(1.0, 2400 / both.shape[1])
    both = cv2.resize(both, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    for txt, x in (("original", 10), ("undistorted: straight edges should look straight", both.shape[1] // 2 + 10)):
        cv2.putText(both, txt, (x, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.imwrite(path, both)


def run_calibration(views, obj, size, args, n_files, sample_frame=None, log=print):
    if len(views) < MIN_VIEWS:
        log(f"Only {len(views)} usable views: need at least {MIN_VIEWS} (20+ is better).")
        return None
    log(f"Calibrating from {len(views)} views ...")
    res = calibrate(views, obj, size, args.k3, log)
    if not args.k3:
        alt = calibrate(views, obj, size, True, lambda *_: None)
        # a wide lens may need k3; take it only if it clearly fits better
        if alt["rms"] < 0.9 * res["rms"] and len(alt["used"]) >= len(res["used"]):
            log(f"  using k3 too (error {alt['rms']:.3f} vs {res['rms']:.3f} px)")
            res = alt
    text, good = report(res, views, obj, n_files)
    log("\n" + text + "\n")
    board_desc = f"{args.cols}x{args.rows} inner corners, {args.square} mm squares"
    save(res, board_desc)
    os.makedirs(args.dir, exist_ok=True)
    with open(os.path.join(args.dir, "report.txt"), "w") as f:
        f.write(text + "\n")
    if sample_frame is None and res["used"]:
        sample_frame = cv2.imread(os.path.join(args.dir, res["used"][0]["name"]))
    if sample_frame is not None:
        undistort_check(res, sample_frame, os.path.join(args.dir, "undistort_check.jpg"))
    log(f"Saved {OUT_NPZ} and {OUT_YML}; report and undistort_check.jpg in {args.dir}/")
    if not good:
        log("Add views as the report says and calibrate again (the saved views are kept).")
    return res


# ---------------------------------------------------------------- frames on disk

def frame_files(d):
    return sorted(glob.glob(os.path.join(d, "view_*.png")))


def load_views(files, pattern, obj, log=print):
    views, size = [], None
    for i, p in enumerate(files):
        img = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        s = (img.shape[1], img.shape[0])
        if size is None:
            size = s
        elif s != size:
            log(f"  {os.path.basename(p)}: {s[0]} x {s[1]}, not {size[0]} x {size[1]} - skipped")
            continue
        c = find_corners(img, pattern)
        log(f"  [{i + 1}/{len(files)}] {os.path.basename(p)}: {'ok' if c is not None else 'board not found - skipped'}")
        if c is not None:
            v = describe_view(c, obj, *size)
            v.update(name=os.path.basename(p), corners=c)
            views.append(v)
    return views, size


# ---------------------------------------------------------------- live capture

def open_camera(args):
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise SystemExit(f"Can't open camera {args.camera}. Try --camera 1, or check the camera permission "
                         "for your terminal (System Settings > Privacy & Security > Camera).")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)               # focus must not change (ignored by some cameras)
    return cap


def read_frame(cap, tries=30):
    for _ in range(tries):
        ok, f = cap.read()
        if ok and f is not None:
            return f
        time.sleep(0.03)
    return None


def draw(frame, views, quick, still, auto, status, hint, msg, undist=None):
    h, w = frame.shape[:2]
    k = min(1.0, 1280 / w)
    show = cv2.resize(undist if undist is not None else frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    sh, sw = show.shape[:2]
    if undist is None:
        cov = coverage(views, w, h)
        over = show.copy()
        for r in range(GRID_Y):
            for c in range(GRID_X):
                x0, y0 = int(c * sw / GRID_X), int(r * sh / GRID_Y)
                x1, y1 = int((c + 1) * sw / GRID_X), int((r + 1) * sh / GRID_Y)
                if cov[r, c]:
                    cv2.rectangle(over, (x0, y0), (x1, y1), (60, 200, 60), -1)
                cv2.rectangle(show, (x0, y0), (x1, y1), (90, 90, 90), 1)
        show = cv2.addWeighted(over, 0.18, show, 0.82, 0)
        for v in views:
            for p in v["corners"][:: 3]:
                cv2.circle(show, (int(p[0] * k), int(p[1] * k)), 2, (60, 220, 60), -1, cv2.LINE_AA)
        if quick is not None:
            col = (0, 220, 0) if still else (0, 200, 255)
            pts = np.int32(quick * k)
            cv2.polylines(show, [pts[[0, args_cols - 1, -1, -args_cols]]], True, col, 2, cv2.LINE_AA)
            for p in pts:
                cv2.circle(show, tuple(p), 3, col, -1, cv2.LINE_AA)
            cv2.circle(show, tuple(pts[0]), 7, (0, 0, 255), 2, cv2.LINE_AA)
    bar = np.full((70, sw, 3), (32, 30, 28), np.uint8)
    cv2.putText(bar, status, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
    cv2.putText(bar, msg or hint, (10, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (120, 220, 255) if msg else (180, 230, 180), 1, cv2.LINE_AA)
    return np.vstack([show, bar])


args_cols = 8           # set in main (used by draw for the board outline)


def capture_loop(args, pattern, obj):
    global args_cols
    args_cols = args.cols
    cap = open_camera(args)
    frame = read_frame(cap)
    if frame is None:
        raise SystemExit("The camera gives no pictures.")
    h, w = frame.shape[:2]
    print(f"Camera {args.camera}: {w} x {h}" + ("" if (w, h) == (args.width, args.height)
                                                else f" (asked for {args.width} x {args.height})"))
    print("Calibrate at the resolution the robot will use: the result only fits that size.\n")

    os.makedirs(args.dir, exist_ok=True)
    files = frame_files(args.dir)
    views = []
    if files:
        print(f"{len(files)} views already in {args.dir}/ - checking them (use --fresh to start over):")
        views, size = load_views(files, pattern, obj)
        if size is not None and size != (w, h):
            raise SystemExit(f"Those views are {size[0]} x {size[1]}, the camera gives {w} x {h}. "
                             "Use --fresh (moves them aside) or the matching --width/--height.")
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 1280, int(1280 * h / w) + 70)

    auto, res, show_und = True, None, False
    prev, still_since, last_cap = None, None, 0.0
    msg, msg_until, dirty = "", 0.0, False
    while True:
        f = read_frame(cap)
        if f is None:
            print("The camera stopped giving pictures.")
            break
        frame = f
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        quick = quick_corners(gray, pattern)
        now = time.time()
        still = False
        if quick is not None and prev is not None and len(prev) == len(quick):
            # the board looks the same turned 180 deg, so the corner order can flip between frames
            motion = min(float(np.median(np.linalg.norm(quick - prev, axis=1))),
                         float(np.median(np.linalg.norm(quick - prev[::-1], axis=1))))
            if motion < 0.004 * w:                   # ~10 px at 2592 wide (preview corners are rough)
                still_since = still_since or now
                still = now - still_since >= 0.6
            else:
                still_since = None
        else:
            still_since = None
        prev = quick

        take = False
        if auto and still and quick is not None and now - last_cap > 1.5:
            d = describe_view(quick, obj, w, h)
            take = novelty(d, views) > 1.0
        key = cv2.waitKey(1) & 0xFF
        if key == ord(" "):
            take = True
        if take:
            if quick is None:
                msg, msg_until = "No board in view.", now + 2
            else:
                c = find_corners(gray, pattern)
                sharp, contrast = sharpness(gray, pattern, c) if c is not None else (None, None)
                if c is None:
                    msg, msg_until = "Board not found at full resolution - hold it still and fully in view.", now + 2.5
                elif sharp is not None and sharp > args.max_blur:
                    msg, msg_until = f"Too blurry ({sharp:.1f} px edges) - keep it still, or more light.", now + 2.5
                elif contrast is not None and contrast < 40:
                    msg, msg_until = "Too little contrast - more light, avoid glare on the paper.", now + 2.5
                else:
                    name = f"view_{time.strftime('%Y%m%d-%H%M%S')}_{len(views):02d}.png"
                    cv2.imwrite(os.path.join(args.dir, name), frame)
                    v = describe_view(c, obj, w, h)
                    v.update(name=name, corners=c)
                    views.append(v)
                    dirty = True
                    print(f"  view {len(views)}: {name}  tilt {v['tilt']:.0f} deg"
                          + (f" ({v['far_edge']} edge away)" if v["far_edge"] else "")
                          + f", fills {v['area'] * 100:.0f} %"
                          + (f", edges {sharp:.1f} px" if sharp is not None else ""))
                    msg, msg_until = f"Took view {len(views)}.", now + 1.2
                last_cap = time.time()
                still_since = None
        if now > msg_until:
            msg = ""

        if key in (ord("q"), 27):
            break
        elif key == ord("a"):
            auto = not auto
            msg, msg_until = f"auto-capture {'on' if auto else 'off'}", now + 1.5
        elif key == ord("u") and views:
            v = views.pop()
            os.makedirs(os.path.join(args.dir, "removed"), exist_ok=True)
            shutil.move(os.path.join(args.dir, v["name"]), os.path.join(args.dir, "removed", v["name"]))
            dirty = True
            msg, msg_until = f"Removed {v['name']} (moved to {args.dir}/removed/)", now + 2
            print("  removed", v["name"])
        elif key == ord("c"):
            res = run_calibration(views, obj, (w, h), args, len(frame_files(args.dir)), frame)
            dirty = dirty and res is None
            show_und = res is not None
        elif key == ord("v"):
            if res is None:
                msg, msg_until = "Calibrate first (c).", now + 1.5
            else:
                show_und = not show_und

        tilted = sum(v["tilt"] >= 20 for v in views)
        status = (f"views {len(views)}   tilted {tilted}   auto {'ON' if auto else 'off'}   "
                  + ("STILL" if still else "board found" if quick is not None else "no board")
                  + (f"   calib {res['rms']:.2f} px" if res is not None else ""))
        und = cv2.undistort(frame, res["K"], res["dist"]) if (show_und and res is not None) else None
        cv2.imshow(WIN, draw(frame, views, quick, still, auto, status, next_hint(views, w, h), msg, und))

    cap.release()
    cv2.destroyAllWindows()
    if dirty and len(views) >= MIN_VIEWS:
        print("\nNew views since the last calibration: calibrating before quitting.")
        run_calibration(views, obj, (w, h), args, len(frame_files(args.dir)), frame)
    elif dirty:
        print(f"\n{len(views)} views saved in {args.dir}/ - run again to add more (need {MIN_VIEWS}+).")


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=2592)
    ap.add_argument("--height", type=int, default=1520)
    ap.add_argument("--cols", type=int, default=8, help="inner corners along the long side (squares - 1)")
    ap.add_argument("--rows", type=int, default=6, help="inner corners along the short side (squares - 1)")
    ap.add_argument("--square", type=float, default=25.0, help="measured square size, mm")
    ap.add_argument("--dir", default="calib_frames", help="folder for the views")
    ap.add_argument("--images", metavar="DIR", help="only calibrate from the views saved in DIR")
    ap.add_argument("--fresh", action="store_true", help="move the old views aside and start a new set")
    ap.add_argument("--k3", action="store_true", help="always fit the 3rd radial distortion term")
    ap.add_argument("--max-blur", type=float, default=5.0, help="reject views whose edges are wider than this (px)")
    args = ap.parse_args()
    pattern = (args.cols, args.rows)
    obj = board_points(args.cols, args.rows, args.square)
    print(f"Board: {args.cols} x {args.rows} inner corners ({args.cols + 1} x {args.rows + 1} squares), "
          f"{args.square} mm squares")

    if args.images:
        args.dir = args.images
        files = frame_files(args.images)
        if not files:
            raise SystemExit(f"No view_*.png pictures in {args.images}/")
        views, size = load_views(files, pattern, obj)
        run_calibration(views, obj, size, args, len(files))
        return
    if args.fresh and frame_files(args.dir):
        old = f"{args.dir}_old_{time.strftime('%Y%m%d-%H%M%S')}"
        shutil.move(args.dir, old)
        print(f"Old views moved to {old}/")
    capture_loop(args, pattern, obj)


if __name__ == "__main__":
    main()
