"""
Board vision for the 12 x 8 mat: finds the board in the camera picture and
tells which cells have a piece on them.

Board detection (find_board)
    1. Threshold the picture and keep the dark squares of the 8 x 8 board
       (convex 4-sided blobs of a similar size). Pieces hide a few, which is fine.
    2. Fit one lattice (a homography from square units to pixels) through their
       centres, growing out from the square nearest the middle, then sharpen it
       on the inner corners where four squares meet.
    3. Slide an 8 x 8 window over the lattice to find where the checker pattern
       starts and ends.
    4. The capture area (4 columns of plain white boxes) is the side of the board
       with paper beyond it; the other sides have only a thin margin, then table.
    5. Return the 4 outer corners of the whole 12 x 8 grid in camera pixels,
       ordered Top-Left, Top-Right, Bottom-Right, Bottom-Left of the mat with the
       capture area on the right - the order grid_mask.GridMask expects.

Piece tracking (OccupancyModel)
    Every cell gets a "something is standing here" score from its texture and
    how far its colour is from an empty square of the same kind. The threshold
    is learned at Capture baseline from the position the game expects (pieces
    on 32 known squares, everything else empty), so lighting does not need
    tuning by hand.

Run on a picture:  python3 board_vision.py frame.jpg   -> writes board_found.jpg
"""

import sys

import cv2
import numpy as np

COLS, ROWS, BOARD = 12, 8, 8


# ─────────────────────────── board detection ───────────────────────────
def _dark_squares(gray):
    """Convex 4-sided dark blobs of a common size: the board's dark squares."""
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    thr, th = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    # erode so diagonal neighbours (touching at one corner) come apart
    th = cv2.erode(th, np.ones((3, 3), np.uint8), iterations=2)
    # RETR_LIST, not EXTERNAL: when the table around the mat is dark too, the dark
    # squares are holes inside the white mat, not outermost contours
    cnts, _ = cv2.findContours(th, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    min_area = gray.size * 0.0004
    quads = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        ap = cv2.approxPolyDP(c, 0.08 * cv2.arcLength(c, True), True)
        if len(ap) != 4 or not cv2.isContourConvex(ap):
            continue
        if a / max(cv2.contourArea(cv2.convexHull(c)), 1) < 0.85:
            continue
        pts = ap.reshape(4, 2).astype(np.float32)
        ctr = pts.mean(axis=0)
        # clockwise in the image (y points down), any starting corner
        pts = pts[np.argsort(np.arctan2(pts[:, 1] - ctr[1], pts[:, 0] - ctr[0]))]
        quads.append((a, pts, ctr))
    if len(quads) >= 4:
        med = np.median([q[0] for q in quads])
        quads = [q for q in quads if 0.4 * med < q[0] < 2.5 * med]
    return quads, thr


def _fit_lattice(quads, img_ctr):
    """Homography from lattice units (1 = one square) to pixels.
    Dark squares sit on cells (i, j) with i + j even. Tries the few squares
    nearest the picture centre as the seed (one may be a poor quad, e.g. half
    in shadow) and keeps the fit that explains the most squares."""
    best_H, best_cells = None, None
    for seed in sorted(quads, key=lambda q: np.linalg.norm(q[2] - img_ctr))[:8]:
        H, cells = _fit_from_seed(quads, seed)
        if H is not None and (best_cells is None or len(cells) > len(best_cells)):
            best_H, best_cells = H, cells
    return best_H, best_cells


def _fit_from_seed(quads, seed):
    unit = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    H = cv2.getPerspectiveTransform(unit, seed[1])
    centres = np.float32([q[2] for q in quads])
    cells = None
    for radius in (2.5, 4.5, 7.5, 99):
        lat = cv2.perspectiveTransform(centres[None], np.linalg.inv(H))[0] - 0.5
        rnd = np.round(lat)
        ok = (np.abs(lat - rnd).max(axis=1) < 0.3) & ((rnd.sum(axis=1) % 2) == 0) \
             & (np.abs(rnd).max(axis=1) <= radius)
        if ok.sum() < 4:
            return None, None
        src = rnd[ok] + 0.5
        H, _ = cv2.findHomography(src, centres[ok], cv2.RANSAC, 3.0)
        if H is None:
            return None, None
        cells = rnd[ok].astype(int)
    return H, cells


def _refine_on_corners(gray, H, cells):
    """Sharpen H on the X-corners between the found dark squares."""
    (i0, j0), (i1, j1) = cells.min(axis=0), cells.max(axis=0)
    lat = np.float32([[i, j] for i in range(i0, i1 + 2) for j in range(j0, j1 + 2)])
    pred = cv2.perspectiveTransform(lat[None], H)[0]
    h, w = gray.shape
    inside = (pred[:, 0] > 6) & (pred[:, 0] < w - 6) & (pred[:, 1] > 6) & (pred[:, 1] < h - 6)
    lat, pred = lat[inside], pred[inside]
    if len(pred) < 8:
        return H
    found = cv2.cornerSubPix(gray, pred.copy().reshape(-1, 1, 2), (4, 4), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 30, 0.05)).reshape(-1, 2)
    keep = np.linalg.norm(found - pred, axis=1) < 3.0
    if keep.sum() < 8:
        return H
    H2, _ = cv2.findHomography(lat[keep], found[keep], cv2.RANSAC, 1.5)
    return H2 if H2 is not None else H


def _sample(img, H, cells, half=0.18):
    """Median pixel of a small patch at the centre of each lattice cell, None when off-picture."""
    h, w = img.shape[:2]
    out = []
    for (i, j) in cells:
        c = cv2.perspectiveTransform(np.float32([[[i + 0.5, j + 0.5]]]), H)[0, 0]
        e = cv2.perspectiveTransform(np.float32([[[i + 0.5 + half, j + 0.5]]]), H)[0, 0]
        r = max(2, int(np.linalg.norm(e - c)))
        x, y = int(round(c[0])), int(round(c[1]))
        if x - r < 0 or y - r < 0 or x + r >= w or y + r >= h:
            out.append(None)
        else:
            out.append(np.median(img[y - r:y + r + 1, x - r:x + r + 1].reshape(-1, img.shape[2] if img.ndim == 3 else 1), axis=0))
    return out


def _board_window(gray, H, cells, thr):
    """Lattice cell (x0, y0) where the 8 x 8 board starts."""
    # a stray dark blob (ArUco marker, gantry part) that happens to land on the
    # lattice far from the others would stretch the extent: keep squares that have
    # another found square within 2 cells
    if len(cells) > 4:
        d = np.abs(cells[:, None, :] - cells[None, :, :]).max(axis=2)
        np.fill_diagonal(d, 99)
        near = d.min(axis=1) <= 2
        if near.sum() >= 4:
            cells = cells[near]
    # still wider than the board (e.g. a corner marker next to a piece that reads as a
    # dark square): keep the 8 x 8 window holding the most squares
    (i0, j0), (i1, j1) = cells.min(axis=0), cells.max(axis=0)
    if i1 - i0 > 7 or j1 - j0 > 7:
        best = None
        for a in range(i0, max(i0, i1 - 7) + 1):
            for b in range(j0, max(j0, j1 - 7) + 1):
                inside = (cells[:, 0] >= a) & (cells[:, 0] <= a + 7) & (cells[:, 1] >= b) & (cells[:, 1] <= b + 7)
                if best is None or inside.sum() > best.sum():
                    best = inside
        if best.sum() >= 0.8 * len(cells):
            cells = cells[best]
    (i0, j0), (i1, j1) = cells.min(axis=0), cells.max(axis=0)
    if i1 - i0 > 7 or j1 - j0 > 7:
        return None
    lo, hi = min(i0, j0) - 9, max(i1, j1) + 9
    grid = [(i, j) for i in range(lo, hi) for j in range(lo, hi)]
    vals = dict(zip(grid, _sample(gray[..., None], H, grid)))

    def cell_score(i, j, inside):
        v = vals.get((i, j))
        if v is None:
            return 0
        dark = v[0] < thr
        want_dark = (i + j) % 2 == 0
        if inside:
            # a dark square is strong evidence, a light one weak (paper is light too)
            if want_dark:
                return 1 if dark else -2
            return 0.5 if not dark else -1
        return -2 if dark and want_dark else 0          # a dark square outside the board

    out = []
    for x0 in range(i1 - 7, i0 + 1):
        for y0 in range(j1 - 7, j0 + 1):
            s = 0
            for i in range(x0 - 1, x0 + 9):
                for j in range(y0 - 1, y0 + 9):
                    s += cell_score(i, j, x0 <= i < x0 + 8 and y0 <= j < y0 + 8)
            out.append((s, x0, y0))
    return sorted(out, reverse=True)


# mat (U, V) -> lattice (x, y) for each side the capture area can be on; all
# proper rotations, so the mat is never mirrored
def _mat_to_lattice(side, x0, y0):
    return {
        "+x": lambda U, V: (x0 + U, y0 + V),
        "-x": lambda U, V: (x0 + 8 - U, y0 + 8 - V),
        "+y": lambda U, V: (x0 + 8 - V, y0 + U),
        "-y": lambda U, V: (x0 + V, y0 + 8 - U),
    }[side]


def _capture_side(hsv, H, x0, y0):
    """The side with plain paper beyond the board: white, unsaturated."""
    scores = {}
    for side in ("+x", "-x", "+y", "-y"):
        f = _mat_to_lattice(side, x0, y0)
        cells = [tuple(int(v) for v in f(U + 0.0, V + 0.0)) for U in range(8, 12) for V in range(8)]
        # f gives the lattice corner; the cell itself is the one whose min corner that is
        samp = [s for s in _sample(hsv, H, [_cell_of(side, c) for c in cells]) if s is not None]
        if not samp:
            scores[side] = -1
            continue
        paper = [s[1] < 70 and s[2] > 140 for s in samp]
        # just past the ends of the capture area there must be no paper (it is exactly 8 rows long)
        ends = [tuple(int(v) for v in f(U + 0.0, V + 0.0)) for U in range(8, 12) for V in (-1, 8)]
        esamp = [s for s in _sample(hsv, H, [_cell_of(side, c) for c in ends]) if s is not None]
        overrun = sum(s[1] < 70 and s[2] > 140 for s in esamp) / 8
        scores[side] = sum(paper) / 32 + 0.2 * (sum(paper) / len(paper)) - 0.5 * overrun
    return max(scores, key=scores.get), scores


def _cell_of(side, corner):
    """Lattice cell whose mat-space min corner maps to `corner` (rotations move it)."""
    x, y = corner
    return {"+x": (x, y), "-x": (x - 1, y - 1), "+y": (x - 1, y), "-y": (x, y - 1)}[side]


def find_board(frame):
    """Finds the 12 x 8 grid. Returns a dict:
       ok, corners (4 x 2, mat TL/TR/BR/BL), board (4 x 2 outline of the 8 x 8),
       squares (dark squares found), visible (share of the 96 cells in view),
       dark_corner ("TL"/"TR" pair the dark corners of the 8 x 8 are on), message."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    h, w = gray.shape
    quads, thr = _dark_squares(gray)
    if len(quads) < 6:
        return {"ok": False, "squares": len(quads),
                "message": f"Found only {len(quads)} dark squares. Point the camera at the board and light it evenly."}
    H, cells = _fit_lattice(quads, np.float32([w / 2, h / 2]))
    if H is None:
        return {"ok": False, "squares": len(quads), "message": "The dark squares don't line up into a grid."}
    H = _refine_on_corners(gray, H, cells)
    wins = _board_window(gray, H, cells, thr)
    if wins is None:
        return {"ok": False, "squares": len(quads), "message": "More than 8 columns of dark squares: is a second board or pattern in view?"}
    # Pieces hide dark squares (black pieces look like dark squares), so the
    # square pattern alone can be off by a row or column. The capture area
    # can't be hidden by the start position: it must sit flush against the
    # board and span exactly its 8 rows. Pick the window + side that agree best.
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    best = None
    top = wins[0][0]
    for s, wx, wy in wins:
        if s < top - 24:
            break
        sd, sc = _capture_side(hsv, H, wx, wy)
        total = s + 24 * sc[sd]
        if best is None or total > best[0]:
            best = (total, wx, wy, sd, sc)
    _, x0, y0, side, side_scores = best
    f = _mat_to_lattice(side, x0, y0)

    def to_img(pts):
        lat = np.float32([f(U, V) for U, V in pts])
        return cv2.perspectiveTransform(lat[None], H)[0]

    corners = to_img([(0, 0), (12, 0), (12, 8), (0, 8)])
    board = to_img([(0, 0), (8, 0), (8, 8), (0, 8)])
    centres = to_img([(U + 0.5, V + 0.5) for U in range(12) for V in range(8)])
    visible = float(np.mean((centres[:, 0] >= 0) & (centres[:, 0] < w) & (centres[:, 1] >= 0) & (centres[:, 1] < h)))
    # which pair of board corners is dark: top-left/bottom-right or top-right/bottom-left (mat view)
    tl_lat = f(0.5, 0.5)
    tl_dark = (int(np.floor(tl_lat[0])) + int(np.floor(tl_lat[1]))) % 2 == 0
    msg = f"Board found ({len(cells)} dark squares used)."
    if side_scores[side] < 0.5:
        msg += " Not sure which side the capture area is on: keep it in view."
    if visible < 0.999:
        msg += f" Only {round(visible * 96)} of 96 cells are in the picture: move or raise the camera so the whole mat shows."
    return {"ok": True, "corners": corners, "board": board, "squares": int(len(cells)),
            "visible": visible, "dark_corners": "TL-BR" if tl_dark else "TR-BL",
            "capture_side_score": round(float(side_scores[side]), 2), "message": msg}


# ─────────────────────────── a1 orientation ───────────────────────────
# Where a1 is on the mat (capture area on the right). The board is never
# mirrored, so the 4 choices are the 4 rotations; a1 is always a dark square.
#   rot 0: a1 bottom-left, files left->right, ranks bottom->top (White at the bottom)
#   rot 1: a1 top-left, files top->bottom, ranks left->right (White on the left)
#   rot 2: a1 top-right (White at the top)
#   rot 3: a1 bottom-right (White on the right, next to the capture area)
A1_CORNER = {0: "bottom-left", 1: "top-left", 2: "top-right", 3: "bottom-right"}


def square_to_cell(file, rank, rot):
    """(file 0..7, rank 0..7) -> (col 0..7, row 0..7) on the mat."""
    return {0: (file, 7 - rank), 1: (rank, file), 2: (7 - file, rank), 3: (7 - rank, 7 - file)}[rot]


def cell_to_square(col, row, rot):
    for f in range(8):
        for r in range(8):
            if square_to_cell(f, r, rot) == (col, row):
                return f, r
    raise ValueError


def rotations_for(dark_corners):
    """Rotations that put a1 on a dark corner."""
    return (0, 2) if dark_corners == "TR-BL" else (1, 3)


# ─────────────────────────── piece tracking ───────────────────────────
class OccupancyModel:
    """Per-cell "is a piece standing here" from the warped 1200 x 800 mat."""

    CELL = 100
    MARGIN = 22

    def __init__(self):
        self.ref = None          # per-cell (L, a, b) of an empty cell of that kind, 8 x 12 x 3
        self.thr = None          # learned score threshold
        self.kind = None         # 0 light square, 1 dark square, 2 capture box

    def features(self, warped):
        lab = cv2.cvtColor(warped, cv2.COLOR_BGR2LAB).astype(np.float32)
        gray = cv2.GaussianBlur(cv2.cvtColor(warped, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        edges = cv2.Canny(gray, 40, 120)
        m, c = self.MARGIN, self.CELL
        col = np.zeros((ROWS, COLS, 3), np.float32)
        tex = np.zeros((ROWS, COLS), np.float32)
        for r in range(ROWS):
            for k in range(COLS):
                y1, y2, x1, x2 = r * c + m, (r + 1) * c - m, k * c + m, (k + 1) * c - m
                patch = lab[y1:y2, x1:x2].reshape(-1, 3)
                col[r, k] = np.median(patch, axis=0)
                tex[r, k] = gray[y1:y2, x1:x2].std() + 60 * edges[y1:y2, x1:x2].mean() / 255
        return col, tex

    def _kinds(self, col):
        kind = np.full((ROWS, COLS), 2, np.int8)
        L = col[:, :BOARD, 0]
        # the board's two square colours from its own picture: lower half of L = dark
        split = (np.percentile(L, 20) + np.percentile(L, 80)) / 2
        kind[:, :BOARD] = np.where(L < split, 1, 0)
        # tidy by the checker pattern: majority vote of each parity
        par = (np.add.outer(np.arange(ROWS), np.arange(BOARD)) % 2)
        dark_par = 1 if (kind[:, :BOARD][par == 1] == 1).mean() > 0.5 else 0
        kind[:, :BOARD] = np.where(par == dark_par, 1, 0)
        return kind

    def calibrate(self, warped, occupied, known=None):
        """occupied: 8 x 12 bools of where pieces are expected right now.
        known: 8 x 12 bools of the cells whose state is certain (default: all)."""
        known = np.ones_like(occupied) if known is None else known
        col, tex = self.features(warped)
        self.kind = self._kinds(col)
        self.ref = np.zeros_like(col)
        for k in (0, 1, 2):
            empty = (self.kind == k) & ~occupied & known
            if empty.any():
                self.ref[self.kind == k] = np.median(col[empty], axis=0)
            else:   # no empty cell of this kind visible: fall back to all of them
                self.ref[self.kind == k] = np.median(col[self.kind == k], axis=0)
        s = self._score(col, tex)
        occ, emp = s[occupied & known], s[~occupied & known]
        if len(occ) and len(emp):
            lo, hi = np.percentile(emp, 95), np.percentile(occ, 10)
            self.thr = float((lo + hi) / 2) if hi > lo else float(lo * 1.3 + 1)
        else:
            self.thr = float(np.percentile(s, 60))
        return self.state(warped)

    def _score(self, col, tex):
        dcol = np.linalg.norm((col - self.ref) * np.float32([0.6, 1.0, 1.0]), axis=2)
        return dcol + tex

    def state(self, warped):
        """8 x 12 scores and bools, or None before calibration."""
        if self.thr is None:
            return None
        col, tex = self.features(warped)
        s = self._score(col, tex)
        return {"score": s, "occupied": s > self.thr, "thr": self.thr}


# ─────────────────────────── test on a picture ───────────────────────────
if __name__ == "__main__":
    img = cv2.imread(sys.argv[1])
    res = find_board(img)
    print(res["message"])
    out = img.copy()
    if res["ok"]:
        cv2.polylines(out, [res["corners"].astype(np.int32)], True, (0, 255, 0), 2)
        cv2.polylines(out, [res["board"].astype(np.int32)], True, (0, 0, 255), 2)
        for k, p in enumerate(res["corners"]):
            cv2.putText(out, "TL TR BR BL".split()[k], tuple(int(v) for v in np.clip(p, 5, [img.shape[1] - 30, img.shape[0] - 5])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
        print({k: v for k, v in res.items() if k not in ("corners", "board")})
        print("corners", np.round(res["corners"], 1).tolist())
    cv2.imwrite("board_found.jpg", out)
