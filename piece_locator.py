"""
Finds where a chess piece really stands on its square, from the overhead camera, so the
jaws can grab the piece itself rather than the square's centre (people rarely put a piece
back in the middle of its square).

How it works
------------
The camera does not look straight down: it sits about 700 mm above the mat, off to the
side of the a-file, so a piece's top shows up shifted away from its base (up to ~1 mm per
mm of height at the far corner). So:

1.  Every picture is warped to a top-down view of the mat surface (h = 0), PX_PER_MM px
    per mm, with the camera calibration (camera_calib.npz) and the mat's pose
    (gripper_vision.json "board_pose"). In that view the base of a piece sits where it
    really is; everything above it is smeared outward, away from the point under the
    camera (the nadir): every piece looks like a comet whose head is the base.
2.  The piece is what differs from a picture of the EMPTY mat taken with the gantry parked
    (learn_empty): colour difference (Lab, lightness gain-matched per area) or extra edges.
3.  The base's centre across the smear is the median of the piece pixels (a piece is round,
    so its smear is symmetric about the line from the nadir through its centre). Along the
    smear, the head's edge nearest the nadir is the near rim of the base: the centre is one
    base radius (config.PIECE_BASE_MM) further out.

Pictures must be taken with the gantry where it was for the empty picture (parked), or
its parts show up as pieces; locate() checks this when it is given the gantry position.

Mat coordinates: mm from the mat's corner, x along the 12 columns, y along the 8 rows.
"""
import json
import math
import os
import threading
import time

import cv2
import numpy as np

import config

HERE = os.path.dirname(os.path.abspath(__file__))
EMPTY_FILE = os.path.join(HERE, "piece_empty.png")      # the empty mat, top-down (see warp)
META_FILE = os.path.join(HERE, "piece_empty.json")      # gantry position it was taken at, time
DEBUG_FILE = os.path.join(HERE, "piece_locate_debug.jpg")

PX_PER_MM = 2.0
MARGIN_MM = 40.0               # warp this far past the 600 x 400 mm mat on every side
MAT_W, MAT_H = 600.0, 400.0
CELL_MM = 50.0

ROI_MM = 95.0                  # look this far around a square's centre
DE_THR = 22.0                  # Lab colour difference that counts as "a piece is here"
GRAD_THR = 28.0                # extra edge strength that counts too (black piece on a black square)
MIN_PIECE_MM2 = 120.0          # smaller blobs are noise
MAX_SHIFT_MM = 25.0            # a piece found further than this from its square's centre is not trusted
EMPTY_MAX_MM2 = 90.0           # at most this much piece-like area on a square that should be empty
PARKED_TOL_STEPS = 400         # the gantry within this of where it was for the empty picture
LINE_OPEN_PX = 9               # difference strips thinner than this (px; 2 px/mm) are edges, not pieces
ALIGN_MAX_PX = 24              # the picture is shifted onto the empty one by up to this much
PROBE_COVER_MM = 11.0          # probe(): the base area looked at (radius round the square's centre)
PROBE_REACH_MM = 26.0          # ... and how far round it the piece's own pixels are taken
PROBE_MIN_COVER = 0.12         # share of the base area that must differ from the empty mat (empty squares read ~0)
PROBE_MAX_SHIFT_MM = 22.0      # a base further off its square than this is clipped (it is another piece)
SHADOW_RATIO = (0.35, 0.97)    # lightness now / empty in this range, with ...
SHADOW_CHROMA = 9.0            # ... less colour change than this (Lab a, b) = shadow, not piece
LIVE_MIN_MM2 = 300.0           # scan(): smaller blobs are not pieces (a pawn seen from above is ~600)
# live scan of the whole mat (scan): blobs bigger than this are the machine, not a piece
LIVE_MAX_MM2 = 6000.0
LIVE_MAX_EXTENT_MM = 160.0
LIVE_MACHINE_H_MM = 260.0      # gripper / carriage parts up to this high smear out from under them
LIVE_AVOID_MM = 45.0           # blobs this close to that smear line are the machine
LIVE_WHITE_L = 128.0           # Lab lightness (0..255) above which a piece counts as white


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _base_radius(piece):
    d = getattr(config, "PIECE_BASE_MM", {}) or {}
    return 0.5 * float(d.get((piece or "p").lower(), 28.0))


class PieceLocator:
    def __init__(self, frame_fn, pos_fn=None, calib_file=os.path.join(HERE, "camera_calib.npz")):
        """frame_fn() -> the latest camera picture (BGR); pos_fn() -> gantry [x, y, z] steps or None."""
        self.frame_fn = frame_fn
        self.pos_fn = pos_fn
        self.calib_file = calib_file
        self.lock = threading.Lock()
        self._maps = None
        self._pose_key = None
        self.empty = None
        self.meta = {}
        self.last = None
        self._load_empty()

    # ---------- geometry ----------
    def _intrinsics(self):
        z = np.load(self.calib_file)
        return np.float64(z["K"]), np.float64(z["dist"]), tuple(int(v) for v in z["size"])

    def pose_from_frame(self, frame):
        """The mat's pose (rv, tv) in a raw picture, from the 12 x 8 grid (board_vision.find_board)."""
        import board_vision as bv
        r = bv.find_board(frame)
        if not r.get("ok"):
            raise RuntimeError("the mat grid was not found: " + str(r.get("message")))
        K, D, _ = self._intrinsics()
        obj = np.float64([[0, 0, 0], [MAT_W, 0, 0], [MAT_W, MAT_H, 0], [0, MAT_H, 0]])
        ok, rv, tv = cv2.solvePnP(obj, np.float64(r["corners"]), K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            raise RuntimeError("could not work out the mat's pose from the grid")
        return rv.ravel(), tv.ravel()

    def _geometry(self):
        """(K, D, size, rv, tv, nadir_xy, camera height) from the camera calibration and the mat
        pose stored with the empty picture."""
        K, D, size = self._intrinsics()
        bp = self.meta.get("pose")
        if not bp:
            raise RuntimeError("no mat pose yet: Learn empty (it measures the mat's pose from the grid)")
        rv, tv = np.float64(bp["rv"]).reshape(3), np.float64(bp["tv"]).reshape(3)
        R, _ = cv2.Rodrigues(rv)
        cam = -R.T @ tv
        return K, D, size, rv, tv, (float(cam[0]), float(cam[1])), float(-cam[2])

    def _warp_maps(self):
        """remap() tables: top-down mat pixel -> raw camera pixel (distortion included)."""
        K, D, size, rv, tv, nadir, cam_h = self._geometry()
        key = (tuple(np.round(rv, 6)), tuple(np.round(tv, 3)), size)
        if self._maps is None or self._pose_key != key:
            w = int(round((MAT_W + 2 * MARGIN_MM) * PX_PER_MM))
            h = int(round((MAT_H + 2 * MARGIN_MM) * PX_PER_MM))
            u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
            pts = np.stack([u.ravel() / PX_PER_MM - MARGIN_MM, v.ravel() / PX_PER_MM - MARGIN_MM,
                            np.zeros(u.size)], axis=1)
            img, _ = cv2.projectPoints(pts, rv, tv, K, D)
            img = img.reshape(h, w, 2).astype(np.float32)
            self._maps = (img[..., 0].copy(), img[..., 1].copy(), size)
            self._pose_key = key
            self._nadir, self._cam_h = nadir, cam_h
        return self._maps

    def warp(self, frame):
        mx, my, size = self._warp_maps()
        if (frame.shape[1], frame.shape[0]) != size:
            raise RuntimeError(f"the camera gives {frame.shape[1]} x {frame.shape[0]}, its calibration is for {size[0]} x {size[1]}")
        return cv2.remap(frame, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)

    @staticmethod
    def mm_to_px(x, y):
        return (x + MARGIN_MM) * PX_PER_MM, (y + MARGIN_MM) * PX_PER_MM

    @staticmethod
    def px_to_mm(u, v):
        return u / PX_PER_MM - MARGIN_MM, v / PX_PER_MM - MARGIN_MM

    # ---------- pictures ----------
    def _frames(self, n=3, timeout=3.0):
        """Median of n fresh pictures (the camera's buffer may still hold older ones)."""
        got, last, t_end = [], None, time.time() + timeout
        while len(got) < n + 1 and time.time() < t_end:
            f = self.frame_fn()
            if f is None or f is last:
                time.sleep(0.03)
                continue
            last = f
            got.append(f)
        got = got[1:]                       # drop the one that may predate the call
        if not got:
            raise RuntimeError("no picture from the camera")
        return got[0] if len(got) == 1 else np.median(np.stack(got), axis=0).astype(np.uint8)

    def _parked_check(self):
        """None if the gantry is where it was for the empty picture (or that is unknown), else why not."""
        ref = self.meta.get("gantry")
        pos = self.pos_fn() if self.pos_fn else None
        if not ref or not pos:
            return None
        d = max(abs(a - b) for a, b in zip(pos[:2], ref[:2]))
        dz = abs(pos[2] - ref[2])
        if d > PARKED_TOL_STEPS or dz > 4 * PARKED_TOL_STEPS:
            return (f"the gantry is not parked where it was for the empty picture "
                    f"(at {pos}, empty picture at {ref}): its parts would look like pieces")
        return None

    # ---------- empty mat ----------
    def _load_empty(self):
        if os.path.exists(EMPTY_FILE):
            self.empty = cv2.imread(EMPTY_FILE)
            try:
                with open(META_FILE) as f:
                    self.meta = json.load(f)
            except (OSError, ValueError):
                self.meta = {}

    def learn_empty(self, n=5):
        """Takes the empty mat (no pieces on the board or in the capture boxes, gantry parked)."""
        with self.lock:
            frame = self._frames(n=n)
            rv, tv = self.pose_from_frame(frame)
            pos = self.pos_fn() if self.pos_fn else None
            self.meta = {"t": time.time(), "gantry": list(pos) if pos else None,
                         "pose": {"rv": rv.tolist(), "tv": tv.tolist()},
                         "px_per_mm": PX_PER_MM, "margin_mm": MARGIN_MM}
            self._maps = None
            top = self.warp(frame)
            cv2.imwrite(EMPTY_FILE, top)
            with open(META_FILE, "w") as f:
                json.dump(self.meta, f, indent=1)
            self.empty = top
            return {"ok": True, "gantry": self.meta["gantry"], "size": [top.shape[1], top.shape[0]]}

    # ---------- finding pieces ----------
    def _mask(self, top, x0, y0, x1, y1):
        """Piece pixels (bool) in the top-down area [x0, x1) x [y0, y1) (px), vs the empty mat."""
        a = top[y0:y1, x0:x1]
        b = self.empty[y0:y1, x0:x1]
        la = cv2.cvtColor(a, cv2.COLOR_BGR2LAB).astype(np.float32)
        lb = cv2.cvtColor(b, cv2.COLOR_BGR2LAB).astype(np.float32)
        valid = (b.sum(axis=2) > 0) & (a.sum(axis=2) > 0)          # inside the camera's view
        valid = cv2.erode(valid.astype(np.uint8), np.ones((11, 11), np.uint8)).astype(bool)   # not the picture's ragged edge
        # lighting / exposure drift: match the lightness of the two over this area
        ra, rb = la[..., 0][valid], lb[..., 0][valid]
        if ra.size > 50:
            g = float(np.median(ra) / max(1.0, np.median(rb)))
            lb[..., 0] *= min(1.6, max(0.6, g))
        de = np.sqrt(((la - lb) ** 2).sum(axis=2))
        # shadows: the same colour, only darker (lightness drops by a share, a / b stay put).
        # A black piece on a white square is far darker than any shadow; on a black square it is
        # found by its edges below. Shadow pixels do not count as piece pixels.
        ratio = (la[..., 0] + 1.0) / (lb[..., 0] + 1.0)
        chroma = np.hypot(la[..., 1] - lb[..., 1], la[..., 2] - lb[..., 2])
        shadow = (ratio > SHADOW_RATIO[0]) & (ratio < SHADOW_RATIO[1]) & (chroma < SHADOW_CHROMA)
        de = np.where(shadow, 0.0, de)

        def grad(img):                                                # same blur on both: noise is not an edge
            gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
            return cv2.magnitude(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))
        ga, gb = grad(a), grad(b)
        gb = cv2.dilate(gb, np.ones((7, 7), np.uint8))               # empty-mat edges, a little wider (warp jitter)
        ga = np.where(cv2.dilate(shadow.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0, np.minimum(ga, gb + GRAD_THR * 0.5), ga)  # a shadow's soft rim is no edge
        # colour difference: a piece is a solid patch; square edges a few px off are thin strips
        el = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (LINE_OPEN_PX, LINE_OPEN_PX))
        m_de = cv2.morphologyEx(((de > DE_THR) & valid).astype(np.uint8), cv2.MORPH_OPEN, el)
        # extra edges (black piece on a black square): its outline, closed and filled; lines stay lines
        m_g = cv2.morphologyEx((((ga - gb) > GRAD_THR) & valid).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        cs, _ = cv2.findContours(m_g, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(m_g, cs, -1, 1, thickness=cv2.FILLED)
        m_g = cv2.morphologyEx(m_g, cv2.MORPH_OPEN, el)
        m = cv2.morphologyEx(m_de | m_g, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        return m.astype(bool), de

    def align(self, top):
        """Shifts a top-down picture onto the empty one (the camera shakes / creeps a few px):
        phase correlation of the two pictures' edges. Returns the shifted picture."""
        if self.empty is None or self.empty.shape != top.shape:
            return top

        def edges(img):
            g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0).astype(np.float32)
            return cv2.magnitude(cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1))
        (dx, dy), resp = cv2.phaseCorrelate(edges(self.empty), edges(top))
        self.last_shift = [round(dx, 2), round(dy, 2), round(resp, 3)]
        if resp < 0.05 or math.hypot(dx, dy) > ALIGN_MAX_PX or math.hypot(dx, dy) < 0.3:
            return top
        M = np.float64([[1, 0, -dx], [0, 1, -dy]])
        return cv2.warpAffine(top, M, (top.shape[1], top.shape[0]), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)

    def _blob(self, top, cx, cy):
        """The piece pixels around a square centre (cx, cy) mm: (mask, x0, y0) of the blob that
        reaches the square, or (None, ...) when there is none."""
        u, v = self.mm_to_px(cx, cy)
        r = ROI_MM * PX_PER_MM
        h, w = top.shape[:2]
        x0, y0 = max(0, int(u - r)), max(0, int(v - r))
        x1, y1 = min(w, int(u + r)), min(h, int(v + r))
        m, _ = self._mask(top, x0, y0, x1, y1)
        n, lab, stats, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8), 8)
        # the blob that comes closest to the square's centre, if it reaches into the square
        best, best_d = None, None
        yy, xx = np.nonzero(m)
        if not xx.size:
            return None, x0, y0
        cu, cv_ = u - x0, v - y0
        for k in range(1, n):
            if stats[k, cv2.CC_STAT_AREA] / PX_PER_MM ** 2 < MIN_PIECE_MM2:
                continue
            sel = lab[yy, xx] == k
            d = np.min(np.hypot(xx[sel] - cu, yy[sel] - cv_)) / PX_PER_MM
            if d <= 0.5 * CELL_MM and (best_d is None or d < best_d):
                best, best_d = k, d
        if best is None:
            return None, x0, y0
        return lab == best, x0, y0

    def _analyse(self, top, cx, cy, piece):
        self._warp_maps()
        blob, x0, y0 = self._blob(top, cx, cy)
        if blob is None:
            return {"found": False, "why": "no piece seen on the square"}
        yy, xx = np.nonzero(blob)
        X = (xx + x0) / PX_PER_MM - MARGIN_MM
        Y = (yy + y0) / PX_PER_MM - MARGIN_MM
        nx, ny = self._nadir
        ux, uy = cx - nx, cy - ny                        # outward, away from the point under the camera
        L = math.hypot(ux, uy) or 1.0
        ux, uy = ux / L, uy / L
        s = (X - cx) * ux + (Y - cy) * uy               # along the smear (mm, from the square's centre)
        p = -(X - cx) * uy + (Y - cy) * ux              # across it
        rb = _base_radius(piece)
        near = float(np.percentile(s, 2))               # the base's rim nearest the camera
        # across: the median of the pixels near the base (the top can be lopsided: knights)
        base = s <= near + 2 * rb
        across = float(np.median(p[base])) if base.sum() > 20 else float(np.median(p))
        width = float(np.percentile(p[base], 95) - np.percentile(p[base], 5)) if base.sum() > 20 else None  # report only
        along = near + rb
        bx = cx + along * ux - across * uy
        by = cy + along * uy + across * ux
        shift = math.hypot(bx - cx, by - cy)
        out = {"found": True, "mat": [round(bx, 2), round(by, 2)], "shift_mm": [round(bx - cx, 2), round(by - cy, 2)],
               "dist_mm": round(shift, 2), "area_mm2": round(blob.sum() / PX_PER_MM ** 2, 1),
               "base_width_mm": None if width is None else round(width, 1), "base_radius_mm": round(rb, 1),
               "trusted": shift <= MAX_SHIFT_MM}
        if not out["trusted"]:
            out["why"] = f"{shift:.0f} mm from the square's centre: more than {MAX_SHIFT_MM:.0f} mm, not trusted"
        out["_blob"] = (blob, x0, y0, ux, uy, near)
        return out

    def locate(self, square_mm, piece=None, frame=None, debug=False):
        """Where the piece on the square centred at square_mm (mat mm) really stands.
        {"found": bool, "mat": [x, y], "shift_mm": [dx, dy], "trusted": bool, ...} or {"error": why}."""
        with self.lock:
            if self.empty is None:
                return self._keep({"error": "no empty-mat picture yet: clear the board, park the gantry, Learn empty"})
            why = self._parked_check() if frame is None else None
            if why:
                return self._keep({"error": why})
            try:
                top = self.align(self.warp(frame if frame is not None else self._frames()))
            except RuntimeError as e:
                return self._keep({"error": str(e)})
            r = self._analyse(top, float(square_mm[0]), float(square_mm[1]), piece)
            if debug:
                self._debug(top, square_mm, r)
            r.pop("_blob", None)
            r.update(square_mm=[round(float(square_mm[0]), 1), round(float(square_mm[1]), 1)], piece=piece)
            return self._keep(r)

    def locate_many(self, targets, debug=False):
        """locate() for several squares from ONE picture: targets = [(name, square_mm, piece)]."""
        with self.lock:
            if self.empty is None:
                return {n: {"error": "no empty-mat picture yet"} for n, _, _ in targets}
            why = self._parked_check()
            if why:
                return {n: {"error": why} for n, _, _ in targets}
            try:
                top = self.align(self.warp(self._frames()))
            except RuntimeError as e:
                return {n: {"error": str(e)} for n, _, _ in targets}
            out = {}
            for name, sq, piece in targets:
                r = self._analyse(top, float(sq[0]), float(sq[1]), piece)
                r.pop("_blob", None)
                r.update(square_mm=[round(float(sq[0]), 1), round(float(sq[1]), 1)], piece=piece)
                out[name] = r
            if debug and targets:
                self._debug(top, targets[0][1], None, many=out)
            self.last = {"many": out, "t": time.time()}
            return out

    def is_empty(self, square_mm, frame=None):
        """True when nothing piece-like covers the square (only its own base area is looked at)."""
        with self.lock:
            if self.empty is None:
                return None
            if frame is None and self._parked_check():
                return None
            top = self.align(self.warp(frame if frame is not None else self._frames()))
            u, v = self.mm_to_px(*square_mm)
            r = int(0.4 * CELL_MM * PX_PER_MM)
            x0, y0 = int(u - r), int(v - r)
            m, _ = self._mask(top, max(0, x0), max(0, y0), int(u + r), int(v + r))
            return bool(m.sum() / PX_PER_MM ** 2 <= EMPTY_MAX_MM2)

    # ---------- dashboard ----------
    def _debug(self, top, square_mm, r, many=None):
        img = top.copy()
        def dot(xy, col, rad=5):
            u, v = self.mm_to_px(*xy)
            cv2.circle(img, (int(u), int(v)), rad, col, 2)
        for res in ([r] if r else list((many or {}).values())):
            if not res:
                continue
            sq = res.get("square_mm") or square_mm
            dot(sq, (255, 160, 0), 4)
            if res.get("_blob"):
                blob, x0, y0, *_ = res["_blob"]
                ov = img[y0:y0 + blob.shape[0], x0:x0 + blob.shape[1]]
                ov[blob] = (0.5 * ov[blob] + [0, 0, 127]).astype(np.uint8)
            if res.get("found"):
                dot(res["mat"], (0, 255, 0), 7)
                rad = int(res["base_radius_mm"] * PX_PER_MM)
                u, v = self.mm_to_px(*res["mat"])
                cv2.circle(img, (int(u), int(v)), rad, (0, 255, 0), 1)
        cv2.imwrite(DEBUG_FILE, img)

    def _keep(self, r):
        r["t"] = time.time()
        self.last = r
        return r

    # ---------- one square of the last scan ----------
    def probe(self, cx, cy, piece=None, min_cover=None):
        """Is there a piece standing on the square centred at (cx, cy) mm in the last scan()? Looks
        at the square's own base area only, so pieces whose leaning tops merge into one blob
        are still told apart. {"present", "cover", "mat", "color"}."""
        live = getattr(self, "_live", None)
        if live is None:
            return {"present": False, "cover": 0.0}
        m, lab_img = live
        h, w = m.shape
        u, v = self.mm_to_px(cx, cy)
        R = PROBE_REACH_MM * PX_PER_MM
        x0, y0, x1, y1 = max(0, int(u - R)), max(0, int(v - R)), min(w, int(u + R) + 1), min(h, int(v + R) + 1)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        X, Y = xx / PX_PER_MM - MARGIN_MM, yy / PX_PER_MM - MARGIN_MM
        d = np.hypot(X - cx, Y - cy)
        sub = m[y0:y1, x0:x1]
        core = d <= PROBE_COVER_MM
        cover = float(sub[core].mean()) if core.any() else 0.0
        if cover < (PROBE_MIN_COVER if min_cover is None else min_cover):
            return {"present": False, "cover": round(cover, 2)}
        sel = sub & (d <= PROBE_REACH_MM)
        Xs, Ys = X[sel], Y[sel]
        nx, ny = self._nadir
        ux, uy = cx - nx, cy - ny
        L = math.hypot(ux, uy) or 1.0
        ux, uy = ux / L, uy / L
        sa = (Xs - cx) * ux + (Ys - cy) * uy
        pa = -(Xs - cx) * uy + (Ys - cy) * ux
        rb = _base_radius(piece)
        near = float(np.percentile(sa, 2))
        base = sa <= near + 2 * rb
        across = float(np.median(pa[base])) if base.sum() > 20 else float(np.median(pa))
        along = near + rb
        k = min(1.0, PROBE_MAX_SHIFT_MM / max(1e-6, math.hypot(along, across)))
        along, across = along * k, across * k
        bx, by = cx + along * ux - across * uy, cy + along * uy + across * ux
        Lm = float(np.median(lab_img[y0:y1, x0:x1, 0][sub & core]))
        return {"present": True, "cover": round(cover, 2), "mat": [round(bx, 1), round(by, 1)],
                "color": "w" if Lm >= LIVE_WHITE_L else "b", "L": round(Lm)}

    # ---------- the whole mat, live ----------
    def scan(self, frame=None, avoid=()):
        """Every piece on the mat in one picture (the live 3D view): {"ok", "pieces": [{"mat": [x, y],
        "cell": [col, row], "color": "w"|"b", "area_mm2"}], "dropped": n} or {"ok": False, "why"}.
        avoid: mat (x, y) mm points under gantry parts (the gripper now, and where it stood for the
        empty picture): blobs on the line from there away from the camera are the machine, not pieces."""
        if self.empty is None:
            return {"ok": False, "why": "no empty-mat picture yet: clear the board, park the gantry, Learn empty"}
        frame = self.frame_fn() if frame is None else frame
        if frame is None:
            return {"ok": False, "why": "no picture from the camera"}
        top = self.align(self.warp(frame))
        h, w = top.shape[:2]
        m, de = self._mask(top, 0, 0, w, h)
        n, lab, stats, cents = cv2.connectedComponentsWithStats(m.astype(np.uint8), 8)
        nx, ny = self._nadir
        D = self._cam_h
        segs = []
        for a in avoid or ():
            if a is None:
                continue
            ax, ay = float(a[0]), float(a[1])
            k = D / max(1.0, D - LIVE_MACHINE_H_MM)            # a part this high lands this much further out
            segs.append((ax, ay, nx + (ax - nx) * k, ny + (ay - ny) * k))
        lab_img = cv2.cvtColor(top, cv2.COLOR_BGR2LAB)
        self._live = (m, lab_img)                            # for probe(): one square at a time
        out, dropped = [], 0
        for k in range(1, n):
            area = stats[k, cv2.CC_STAT_AREA] / PX_PER_MM ** 2
            ext = max(stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT]) / PX_PER_MM
            if area < LIVE_MIN_MM2:                          # a whole piece seen from above is far bigger
                continue
            if area > LIVE_MAX_MM2 or ext > LIVE_MAX_EXTENT_MM:       # the bridge / gantry, a hand, a shadow
                dropped += 1
                continue
            yy, xx = np.nonzero(lab == k)
            X, Y = xx / PX_PER_MM - MARGIN_MM, yy / PX_PER_MM - MARGIN_MM
            cx, cy = float(X.mean()), float(Y.mean())
            if any(_seg_dist(px_, py_, *sg) < LIVE_AVOID_MM for sg in segs
                   for px_, py_ in ((cx, cy), (float(np.percentile(X, 50)), float(np.percentile(Y, 50))))):
                dropped += 1
                continue
            ux, uy = cx - nx, cy - ny                            # outward, away from the point under the camera
            L = math.hypot(ux, uy) or 1.0
            ux, uy = ux / L, uy / L
            sa = (X - cx) * ux + (Y - cy) * uy
            pa = -(X - cx) * uy + (Y - cy) * ux
            rb = _base_radius(None)
            near = float(np.percentile(sa, 2))
            base = sa <= near + 2 * rb
            across = float(np.median(pa[base])) if base.sum() > 20 else float(np.median(pa))
            bx, by = cx + (near + rb) * ux - across * uy, cy + (near + rb) * uy + across * ux
            if not (0 <= bx <= MAT_W and 0 <= by <= MAT_H):     # pieces stand on the mat
                continue
            L_med = float(np.median(lab_img[yy, xx, 0]))
            out.append({"mat": [round(bx, 1), round(by, 1)], "cell": [int(bx // CELL_MM), int(by // CELL_MM)],
                        "color": "w" if L_med >= LIVE_WHITE_L else "b", "L": round(L_med),
                        "area_mm2": round(area), "out": [round(ux, 4), round(uy, 4)], "rb": round(rb, 2)})
        return {"ok": True, "t": time.time(), "pieces": out, "dropped": dropped}

    def status(self):
        return {"empty": self.empty is not None, "empty_meta": self.meta, "last": self.last,
                "debug_image": os.path.exists(DEBUG_FILE)}
