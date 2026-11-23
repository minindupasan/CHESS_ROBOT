"""
Piece detector for the overhead (low resolution) camera.

For every cell of the 12 x 8 mat it estimates:
  p_occ    probability that a piece stands there
  p_white  probability that the piece is white (only meaningful when p_occ is high)

How it works
------------
1.  The mat is warped to a small top-down image (CELL px per cell). Only the
    centre of each cell is used, so neighbouring pieces and grid lines don't leak in.
2.  Each cell is compared with a reference picture of the same cell EMPTY:
      dE    colour difference in CIE-Lab (lighting-compensated, see 4)
      grad  extra edge energy (Sobel magnitude): pieces have outlines, squares are flat
      tex   extra texture (std of lightness)
    Every feature is turned into a z-score against the spread of empty cells of
    the same kind (light square / dark square / capture box), and the positive
    parts are combined into one score.
3.  The occupancy threshold and the white/black split are LEARNED from a known
    position (normally the starting position, 32 pieces + 32 empty squares), so
    the detector adapts to your board, pieces, camera and light.
4.  Lighting drift is handled twice: a per-kind gain (median lightness of cells
    believed empty, now vs reference) is applied every frame, and references of
    cells that are confidently empty while the board is still are slowly updated.
5.  Results are smoothed over time (EMA) with hysteresis, so a flicker of noise
    doesn't toggle a square.

Marked black pieces
--------------------
On dark squares a black piece can look exactly like the empty square. A small
light dot on the top of each black piece fixes that: on dark squares the
detector also looks for a small bright spot (white top-hat of lightness).
Tall pieces lean outward in the picture (the camera looks down from above
the middle of the mat), so the top of a piece is not over the cell centre but
shifted away from the point under the camera. The search area is therefore a
short stripe from the cell centre outward along that lean, long enough for
pawns to kings (lean up to LEAN_MAX x the distance to the point under the camera,
capped at LEAN_CAP cells).

Cells whose empty look was never seen (occupied during calibration) borrow a
reference interpolated from nearby empty cells of the same kind, and learn their
own as soon as they are seen empty.
"""

import cv2
import numpy as np

COLS, ROWS, BOARD = 12, 8, 8
CELL = 48                     # px per cell in the detector's own warp (576 x 384)
INNER = 0.22                  # ignore this fraction of the cell on each side
EPS = 1e-6

LIGHT, DARK, CAPTURE = 0, 1, 2

# top marks on black pieces (see above)
LEAN_MAX = 0.15               # piece height / (camera height - piece height), tallest piece
LEAN_CAP = 0.6                # longest lean searched, in cells
SPOT_R = 0.3                  # half width of the search stripe, in cells
SPOT_MAX = 0.12               # largest mark, in cell areas (bigger bright areas are squares / white pieces)
SPOT_MIN_PX = 12              # mark pixels needed for "a mark is here"


def _sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -30, 30)))


class PieceDetector:
    def __init__(self, cell=CELL):
        self.cell = cell
        self.size = (COLS * cell, ROWS * cell)
        self.H = None                         # camera px -> detector warp
        self.calibrated = False
        # references, per cell
        self.ref_lab = None                   # 8 x 12 x 3
        self.ref_grad = None                  # 8 x 12
        self.ref_tex = None                   # 8 x 12
        self.ref_seen = None                  # 8 x 12 bool: reference observed directly
        self.kind = None                      # 8 x 12 LIGHT / DARK / CAPTURE
        # learned statistics
        self.sd = None                        # per kind: spread of empty-cell features (3 x 3)
        self.thr = 3.0                        # occupancy score threshold (z units)
        self.occ_scale = 0.3                  # sigmoid width in log(score)
        self.col_mid = np.array([0.0, 0.0, 0.0])     # per kind: white/black split of dL
        self.col_scale = np.array([8.0, 8.0, 8.0])
        # smoothed output
        self.p_occ = None
        self.p_white = None
        self.occupied = None
        self.last = None                      # last raw features / scores (debug, overlay)
        self.frame_size = None                # (w, h) of the camera frame, for the lean
        self.spot_masks = None                # per cell: where its top mark can appear
        self.marks = None                     # (found, total) marked black pieces on dark squares at calibration

    # ------------------------------------------------------------ geometry
    def set_corners(self, corners):
        """corners: 4 x 2 camera px of the mat, TL TR BR BL (mat orientation)."""
        w, h = self.size
        dst = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
        self.H = cv2.getPerspectiveTransform(np.float32(corners), dst)
        self.spot_masks = None

    def warp(self, frame):
        size = (frame.shape[1], frame.shape[0])
        if size != self.frame_size:
            self.frame_size, self.spot_masks = size, None
        return cv2.warpPerspective(frame, self.H, self.size, flags=cv2.INTER_AREA)

    def nadir(self):
        """Point of the mat under the camera, in warp px (taken as the picture centre)."""
        w, h = self.frame_size
        return cv2.perspectiveTransform(np.float32([[[w / 2, h / 2]]]), self.H)[0, 0]

    def _spot_masks(self):
        """For every cell, a mask (in warp px) of where the top of a piece standing
        there can appear: a stripe from the cell centre outward along the lean."""
        c = self.cell
        n = self.nadir()
        W, Hh = self.size
        yy, xx = np.mgrid[0:Hh, 0:W].astype(np.float32)
        masks = {}
        for r in range(ROWS):
            for k in range(COLS):
                ctr = np.float32([(k + 0.5) * c, (r + 0.5) * c])
                lean = LEAN_MAX * (ctr - n)
                ln = float(np.linalg.norm(lean))
                if ln > LEAN_CAP * c:
                    lean *= LEAN_CAP * c / ln
                a, b = ctr + 0.2 * lean, ctr + lean            # shortest to tallest piece
                ab = b - a
                t = np.clip(((xx - a[0]) * ab[0] + (yy - a[1]) * ab[1]) / max(float(ab @ ab), EPS), 0, 1)
                d = np.hypot(xx - (a[0] + t * ab[0]), yy - (a[1] + t * ab[1]))
                m = d <= SPOT_R * c
                ys, xs = np.nonzero(m)
                y1, y2, x1, x2 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
                masks[r, k] = (y1, y2, x1, x2, m[y1:y2, x1:x2])
        return masks

    def spots(self, L, level):
        """Per cell: size (px) of the best isolated small bright blob - a top mark -
        whose centre lies where that cell's piece top would be. level = lightness
        that counts as bright. Light squares, white pieces and slivers of light
        square around pieces are big connected areas, so they are not spots."""
        if self.frame_size is None:
            return np.zeros((ROWS, COLS), np.float32)
        if self.spot_masks is None:
            self.spot_masks = self._spot_masks()
        bright = (cv2.GaussianBlur(L, (3, 3), 0) > level).astype(np.uint8)
        n, lab, stats, cent = cv2.connectedComponentsWithStats(bright, connectivity=8)
        out = np.zeros((ROWS, COLS), np.float32)
        a = stats[:, cv2.CC_STAT_AREA]
        cmax = SPOT_MAX * self.cell ** 2
        for i in np.nonzero((a >= 2) & (a <= cmax))[0]:
            if i == 0:
                continue
            x, y = cent[i]
            xi, yi = int(round(x)), int(round(y))
            for (r, k), (y1, y2, x1, x2, m) in self.spot_masks.items():
                if y1 <= yi < y2 and x1 <= xi < x2 and m[yi - y1, xi - x1]:
                    out[r, k] = max(out[r, k], a[i])
        return out

    def _boxes(self):
        c, m = self.cell, int(round(self.cell * INNER))
        return [(r, k, r * c + m, (r + 1) * c - m, k * c + m, (k + 1) * c - m)
                for r in range(ROWS) for k in range(COLS)]

    # ------------------------------------------------------------ features
    def features(self, warped):
        """Per-cell median Lab, edge energy and texture of the cell centre."""
        lab = cv2.cvtColor(warped, cv2.COLOR_BGR2LAB).astype(np.float32)
        L = cv2.GaussianBlur(lab[..., 0], (3, 3), 0)
        gx = cv2.Sobel(L, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(L, cv2.CV_32F, 0, 1, ksize=3)
        mag = cv2.magnitude(gx, gy)
        col = np.zeros((ROWS, COLS, 3), np.float32)
        grad = np.zeros((ROWS, COLS), np.float32)
        tex = np.zeros((ROWS, COLS), np.float32)
        for r, k, y1, y2, x1, x2 in self._boxes():
            col[r, k] = np.median(lab[y1:y2, x1:x2].reshape(-1, 3), axis=0)
            grad[r, k] = mag[y1:y2, x1:x2].mean()
            tex[r, k] = L[y1:y2, x1:x2].std()
        self._L = lab[..., 0].astype(np.uint8)        # for spots()
        return col, grad, tex

    def _mark_prob(self, col):
        """Probability that a marked black piece stands on each cell (dark squares only).
        A cell whose centre is mostly light holds a white piece: no mark there."""
        light_mid = (np.median(self.ref_lab[self.kind == LIGHT][:, 0]) + np.median(self.ref_lab[self.kind == DARK][:, 0])) / 2
        sp = self.spots(self._L, light_mid)
        p = _sigmoid((sp - SPOT_MIN_PX) / 3.0)
        p[(self.kind != DARK) | (col[..., 0] > light_mid)] = 0.0
        return p, sp

    def _kinds(self, col):
        kind = np.full((ROWS, COLS), CAPTURE, np.int8)
        L = col[:, :BOARD, 0]
        par = np.add.outer(np.arange(ROWS), np.arange(BOARD)) % 2
        dark_par = 1 if L[par == 1].mean() < L[par == 0].mean() else 0
        kind[:, :BOARD] = np.where(par == dark_par, DARK, LIGHT)
        return kind

    # ------------------------------------------------------------ scoring
    def _gain(self, col, believed_empty):
        """Lightness gain per kind: how much brighter/darker the scene is than at calibration."""
        g = np.ones((ROWS, COLS), np.float32)
        for k in (LIGHT, DARK, CAPTURE):
            sel = (self.kind == k) & believed_empty
            if sel.sum() >= 3:
                ratio = np.median(col[sel][:, 0] / np.maximum(self.ref_lab[sel][:, 0], EPS))
                g[self.kind == k] = float(np.clip(ratio, 0.6, 1.6))
        return g

    def _scores(self, col, grad, tex, believed_empty=None):
        if believed_empty is None:
            believed_empty = np.ones((ROWS, COLS), bool)
        gain = self._gain(col, believed_empty)
        ref = self.ref_lab.copy()
        ref[..., 0] *= gain
        d = col - ref
        dE = np.sqrt((0.7 * d[..., 0]) ** 2 + d[..., 1] ** 2 + d[..., 2] ** 2)
        dgrad = grad - self.ref_grad * gain
        dtex = tex - self.ref_tex * gain
        sd = self.sd[self.kind]                                  # 8 x 12 x 3
        z = np.stack([dE / sd[..., 0], dgrad / sd[..., 1], dtex / sd[..., 2]], axis=-1)
        score = np.sqrt((np.maximum(z, 0) ** 2).sum(axis=-1))
        return score, d[..., 0], z

    # ------------------------------------------------------------ calibration
    def calibrate(self, warped, layout):
        """Learn references and thresholds from a known layout.

        layout: 8 x 12 array of 0 empty, 1 white piece, 2 black piece, -1 unknown.
        Needs at least a few empty cells of each board colour."""
        col, grad, tex = self.features(warped)
        self.kind = self._kinds(col)
        empty, occ = layout == 0, layout > 0
        if empty[:, :BOARD].sum() < 6:
            raise ValueError("Calibration needs at least 6 empty board squares in view.")

        self.ref_lab = np.zeros_like(col)
        self.ref_grad = np.zeros_like(grad)
        self.ref_tex = np.zeros_like(tex)
        self.ref_seen = empty.copy()
        yy, xx = np.mgrid[0:ROWS, 0:COLS]
        for r in range(ROWS):
            for k in range(COLS):
                if empty[r, k]:
                    self.ref_lab[r, k], self.ref_grad[r, k], self.ref_tex[r, k] = col[r, k], grad[r, k], tex[r, k]
                    continue
                # interpolate from empty cells of the same kind, nearest first (lighting gradients)
                same = empty & (self.kind == self.kind[r, k])
                if not same.any():
                    same = empty
                dist = np.hypot(yy - r, xx - k)[same]
                w = 1.0 / (dist + 0.5) ** 2
                self.ref_lab[r, k] = (col[same] * w[:, None]).sum(0) / w.sum()
                self.ref_grad[r, k] = (grad[same] * w).sum() / w.sum()
                self.ref_tex[r, k] = (tex[same] * w).sum() / w.sum()

        # spread of each feature over empty cells (leave-one-out against the interpolated reference)
        self.sd = np.zeros((3, 3), np.float32)
        for kd in (LIGHT, DARK, CAPTURE):
            sel = empty & (self.kind == kd)
            if sel.sum() >= 3:
                c = col[sel]
                med = np.median(c, axis=0)
                dE = np.sqrt((0.7 * (c[:, 0] - med[0])) ** 2 + (c[:, 1] - med[1]) ** 2 + (c[:, 2] - med[2]) ** 2)
                g, t = grad[sel], tex[sel]
                self.sd[kd] = [1.4826 * np.median(dE) + 1.5,
                               1.4826 * np.median(np.abs(g - np.median(g))) + 0.15 * np.median(g) + 0.5,
                               1.4826 * np.median(np.abs(t - np.median(t))) + 0.15 * np.median(t) + 0.5]
            else:
                self.sd[kd] = [4.0, 2.0, 2.0]

        # occupancy threshold between empty and occupied scores
        score, dL, _ = self._scores(col, grad, tex, empty)
        s_emp, s_occ = score[empty], score[occ]
        # Scores are compared in log space: the gap between empty (~1) and
        # occupied (~10-1000) is multiplicative. thr sits in the geometric
        # middle; occ_scale is set so the empty P98 and the occupied P5 land
        # at about 5 % and 95 % (sigmoid(+-3)).
        if len(s_occ) >= 4:
            lo, hi = max(np.percentile(s_emp, 98), 0.5), np.percentile(s_occ, 5)
            if hi > lo:
                self.thr = float(np.sqrt(lo * hi))
                self.occ_scale = float(np.clip(np.log(hi / lo) / 6, 0.12, 1.0))
            else:                                                    # classes overlap: favour the pieces
                self.thr = float(max(lo, np.percentile(s_occ, 15)))
                self.occ_scale = 0.3
        else:
            self.thr = float(max(np.percentile(s_emp, 99) * 1.5, 3.0))
            self.occ_scale = 0.3
        self.separation = float(np.percentile(s_occ, 5) / max(np.percentile(s_emp, 98), 0.5)) if len(s_occ) else None

        # white / black split of dL per square colour
        for kd in (LIGHT, DARK, CAPTURE):
            w = dL[(layout == 1) & (self.kind == kd)]
            b = dL[(layout == 2) & (self.kind == kd)]
            if len(w) >= 2 and len(b) >= 2:
                mw, mb = np.median(w), np.median(b)
                self.col_mid[kd] = (mw + mb) / 2
                self.col_scale[kd] = max(abs(mw - mb) / 5, 3.0)
            elif kd == CAPTURE:
                self.col_mid[kd] = (self.col_mid[LIGHT] + self.col_mid[DARK]) / 2
        if np.isnan(self.col_mid).any():
            self.col_mid = np.nan_to_num(self.col_mid)

        pm, _ = self._mark_prob(col)
        bd = (layout == 2) & (self.kind == DARK)
        self.marks = (int((pm[bd] > 0.5).sum()), int(bd.sum()))

        self.calibrated = True
        self.p_occ = np.where(occ, 0.95, 0.05).astype(np.float32)
        self.p_white = np.where(layout == 1, 0.95, np.where(layout == 2, 0.05, 0.5)).astype(np.float32)
        self.occupied = occ.copy()
        return self.update(warped, alpha=1.0)

    # ------------------------------------------------------------ per frame
    def update(self, warped, alpha=0.5, still=True):
        """Process one warped frame. alpha = EMA weight of the new frame.
        still = the board is not being touched (allows reference adaptation)."""
        if not self.calibrated:
            return None
        col, grad, tex = self.features(warped)
        believed_empty = ~self.occupied if self.occupied is not None else None
        score, dL, z = self._scores(col, grad, tex, believed_empty)
        p = _sigmoid((np.log(np.maximum(score, 0.05)) - np.log(self.thr)) / self.occ_scale)
        pw = _sigmoid((dL - self.col_mid[self.kind]) / self.col_scale[self.kind])
        # a top mark on a dark square = a black piece, whatever the rest says
        pm, sp = self._mark_prob(col)
        p = np.maximum(p, pm)
        pw = np.minimum(pw, 1 - pm)
        self.p_occ = (1 - alpha) * self.p_occ + alpha * p
        # colour only learns from frames where the cell looks occupied
        a_w = alpha * np.clip((p - 0.3) / 0.4, 0, 1)
        self.p_white = (1 - a_w) * self.p_white + a_w * pw
        # hysteresis
        self.occupied = np.where(self.occupied, self.p_occ > 0.35, self.p_occ > 0.65)

        if still:     # slow reference adaptation on confidently empty cells
            calm = (self.p_occ < 0.12) & (p < 0.2)
            rate = np.where(self.ref_seen, 0.03, 0.3)[calm]
            self.ref_lab[calm] += rate[:, None] * (col[calm] - self.ref_lab[calm])
            self.ref_grad[calm] += rate * (grad[calm] - self.ref_grad[calm])
            self.ref_tex[calm] += rate * (tex[calm] - self.ref_tex[calm])
            self.ref_seen |= calm
        self.last = {"score": score, "p": p, "dL": dL, "z": z, "feat": (col, grad, tex), "spots": sp, "p_mark": pm}
        return self.state()

    def sync(self, layout):
        """Snap the smoothed belief to a known layout (after a confirmed move)
        without relearning references. layout: 8 x 12, -1 = leave as is."""
        if not self.calibrated:
            return
        known = layout >= 0
        occ = layout > 0
        self.p_occ[known] = np.where(occ, 0.9, 0.1)[known]
        self.occupied[known] = occ[known]
        col = known & occ
        self.p_white[col] = np.where(layout == 1, 0.9, 0.1)[col]

    def learn_empty(self, layout):
        """Squares the game says are empty but whose empty look was never seen
        (a piece stood there at calibration): take their reference from the
        latest frame, if they plausibly look like an empty square of their
        colour (protects against learning a piece as 'empty'). Returns the count."""
        if not self.calibrated or self.last is None:
            return 0
        col, grad, tex = self.last["feat"]
        todo = (layout == 0) & ~self.ref_seen
        n = 0
        for kd in (LIGHT, DARK, CAPTURE):
            cells = todo & (self.kind == kd)
            seen = self.ref_seen & (self.kind == kd) & ~self.occupied
            if not cells.any() or seen.sum() < 3:
                continue
            # compare with the typical empty square of this kind right now
            med_lab, med_g, med_t = np.median(col[seen], axis=0), np.median(grad[seen]), np.median(tex[seen])
            d = col[cells] - med_lab
            dE = np.sqrt((0.7 * d[:, 0]) ** 2 + d[:, 1] ** 2 + d[:, 2] ** 2)
            z = np.stack([dE / self.sd[kd, 0], (grad[cells] - med_g) / self.sd[kd, 1],
                          (tex[cells] - med_t) / self.sd[kd, 2]], axis=-1)
            ok = np.sqrt((np.maximum(z, 0) ** 2).sum(-1)) < max(2 * self.thr, 4.0)
            rr, cc = np.nonzero(cells)
            for r, c, good in zip(rr, cc, ok):
                if good:
                    self.ref_lab[r, c], self.ref_grad[r, c], self.ref_tex[r, c] = col[r, c], grad[r, c], tex[r, c]
                    self.ref_seen[r, c] = True
                    n += 1
        return n

    def state(self):
        if not self.calibrated:
            return None
        return {"p_occ": self.p_occ.copy(), "p_white": self.p_white.copy(),
                "occupied": self.occupied.copy(), "thr": self.thr}
