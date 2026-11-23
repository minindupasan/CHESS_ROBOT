"""
Drawing for the overhead camera: a clean annotated camera view and a top-down
board map. OpenCV only (works the same on the Mac and the Pi), anti-aliased,
drawn at 2x so small labels stay sharp in the browser.

Visual language
  * thin translucent grid, accented board outline, capture area tinted blue
  * coordinates only around the board edge (a-h, 1-8), never on every square
  * camera view: a light / dark ring around each piece the camera sees (the
    piece itself stays visible); board map: white / black discs; faded when unsure
  * red dashed ring  = the game expects a piece here, the camera sees none
  * red solid ring   = the camera sees a piece the game doesn't expect
  * amber squares + arrow = last move;  dashed cyan arrow = detected move to confirm
  * status bar: still / moving / settling, piece count, frame rate
"""

import math

import cv2
import numpy as np

FONT = cv2.FONT_HERSHEY_SIMPLEX
AA = cv2.LINE_AA

# BGR palette
INK = (245, 245, 245)
INK_DIM = (190, 190, 190)
SHADOW = (20, 20, 20)
PANEL = (28, 26, 24)
ACCENT = (235, 190, 70)        # board outline: soft blue
CAPTURE_TINT = (200, 150, 90)
GOOD = (110, 205, 95)
WARN = (40, 175, 245)
BAD = (70, 70, 230)
MOVE = (60, 190, 250)          # amber
CAND = (240, 215, 90)          # cyan
WHITE_FILL, WHITE_EDGE = (240, 240, 240), (45, 45, 45)
BLACK_FILL, BLACK_EDGE = (40, 38, 36), (225, 225, 225)
UNSURE_FILL = (140, 140, 140)

EMPTY, WHITE, BLACK = 0, 1, 2


# ───────────────────────────── primitives ─────────────────────────────
def _pt(p, s=1.0):
    return int(round(p[0] * s)), int(round(p[1] * s))


def blend(img, layer, alpha):
    cv2.addWeighted(layer, alpha, img, 1 - alpha, 0, dst=img)


def overlay(img, bbox, draw, alpha):
    """Translucent drawing limited to bbox (x1, y1, x2, y2): only that patch is
    copied and blended, which keeps the overlay fast on a Raspberry Pi.
    draw(layer, o) draws on the patch; o = patch origin to subtract from points."""
    h, w = img.shape[:2]
    x1, y1 = max(int(bbox[0]), 0), max(int(bbox[1]), 0)
    x2, y2 = min(int(np.ceil(bbox[2])), w), min(int(np.ceil(bbox[3])), h)
    if x2 <= x1 or y2 <= y1:
        return
    sub = img[y1:y2, x1:x2]
    layer = sub.copy()
    draw(layer, (x1, y1))
    img[y1:y2, x1:x2] = cv2.addWeighted(layer, alpha, sub, 1 - alpha, 0)


def _o(p, o):
    return int(round(p[0] - o[0])), int(round(p[1] - o[1]))


def text(img, s, org, scale=0.5, color=INK, thick=1, anchor="lt", shadow=True):
    """Draw text; anchor: l/c/r + t/m/b."""
    (w, h), base = cv2.getTextSize(s, FONT, scale, thick)
    x, y = org
    x -= {"l": 0, "c": w // 2, "r": w}[anchor[0]]
    y += {"t": h, "m": h // 2, "b": 0}[anchor[1]]
    if shadow:
        cv2.putText(img, s, (x + 1, y + 1), FONT, scale, SHADOW, thick + 1, AA)
    cv2.putText(img, s, (x, y), FONT, scale, color, thick, AA)
    return w, h


def pill(img, s, center, scale=0.45, fg=INK, bg=PANEL, alpha=0.75, pad=5, thick=1):
    (w, h), _ = cv2.getTextSize(s, FONT, scale, thick)
    cx, cy = center
    x1, y1, x2, y2 = cx - w // 2 - pad, cy - h // 2 - pad, cx + w // 2 + pad, cy + h // 2 + pad
    r = (y2 - y1) // 2

    def draw(L, o):
        cv2.rectangle(L, _o((x1 + r, y1), o), _o((x2 - r, y2), o), bg, -1, AA)
        cv2.circle(L, _o((x1 + r, cy), o), r, bg, -1, AA)
        cv2.circle(L, _o((x2 - r, cy), o), r, bg, -1, AA)
    overlay(img, (x1 - 2, y1 - 2, x2 + 3, y2 + 3), draw, alpha)
    text(img, s, (cx, cy), scale, fg, thick, "cm", shadow=False)


def dashed_circle(img, c, r, color, thick=2, dashes=14):
    step = 360 / dashes
    for i in range(dashes):
        cv2.ellipse(img, c, (r, r), 0, i * step, i * step + step * 0.55, color, thick, AA)


def arrow(img, a, b, color, thick=4, head=14, shorten=0.0, dashed=False, alpha=0.9):
    a, b = np.float32(a), np.float32(b)
    v = b - a
    L = float(np.linalg.norm(v))
    if L < 1:
        return
    u = v / L
    a2, b2 = a + u * shorten, b - u * shorten
    tip = b2
    base = tip - u * head
    nrm = np.float32([-u[1], u[0]])
    wing1, wing2 = base + nrm * head * 0.55, base - nrm * head * 0.55

    def draw(Lr, o):
        if dashed:
            n = max(int((L - 2 * shorten - head) / (head * 0.9)), 1)
            for i in range(n):
                p = a2 + (base - a2) * (i / n)
                q = a2 + (base - a2) * ((i + 0.55) / n)
                cv2.line(Lr, _o(p, o), _o(q, o), color, thick, AA)
        else:
            cv2.line(Lr, _o(a2, o), _o(base, o), color, thick, AA)
        cv2.fillConvexPoly(Lr, np.int32([_o(tip, o), _o(wing1, o), _o(wing2, o)]), color, AA)
    pts = np.stack([a2, tip, wing1, wing2])
    m = thick + 2
    overlay(img, (pts[:, 0].min() - m, pts[:, 1].min() - m, pts[:, 0].max() + m, pts[:, 1].max() + m), draw, alpha)


def _colours(colour_p):
    if colour_p > 0.65:
        return WHITE_FILL, WHITE_EDGE
    if colour_p < 0.35:
        return BLACK_FILL, BLACK_EDGE
    return UNSURE_FILL, INK


def piece_disc(img, c, r, colour_p, conf, ring=None, dashed_ring=False):
    """Board map mark. colour_p = P(white). conf = P(occupied) scales opacity."""
    fill, edge = _colours(colour_p)
    box = (c[0] - r - 2, c[1] - r - 2, c[0] + r + 6, c[1] + r + 7)
    overlay(img, box, lambda L, o: cv2.circle(L, _o((c[0] + 2, c[1] + 3), o), r, SHADOW, -1, AA), 0.35)

    def draw(L, o):
        cv2.circle(L, _o(c, o), r, fill, -1, AA)
        cv2.circle(L, _o(c, o), r, edge, max(1, r // 8), AA)
    overlay(img, box, draw, float(np.clip(0.35 + (conf - 0.5) * 1.3, 0.35, 0.95)))
    if ring is not None:
        if dashed_ring:
            dashed_circle(img, c, r + max(3, r // 4), ring, max(2, r // 6))
        else:
            cv2.circle(img, c, r + max(3, r // 4), ring, max(2, r // 6), AA)


def piece_ring(img, c, r, colour_p, conf, flag=None, dashed=False):
    """Camera view mark: a ring around the real piece (keeps the piece visible).
    White piece = light ring with dark edge, black piece = dark ring with light edge."""
    main, edge = _colours(colour_p)
    t = max(3, r // 4)

    def draw(L, o):
        cv2.circle(L, _o(c, o), r, edge, t + 4, AA)
        cv2.circle(L, _o(c, o), r, main, t, AA)
    R = r + t + 4
    overlay(img, (c[0] - R, c[1] - R, c[0] + R + 1, c[1] + R + 1), draw,
            float(np.clip(0.45 + (conf - 0.5) * 1.1, 0.45, 0.95)))
    if flag is not None:
        if dashed:
            dashed_circle(img, c, r + t + 3, flag, max(2, t - 1))
        else:
            cv2.circle(img, c, r + t + 3, flag, max(2, t - 1), AA)


# ───────────────────────────── camera view ─────────────────────────────
class CameraOverlay:
    """Annotates camera frames. grid is a GridMask (cell_to_image_poly, square_cell, square_name)."""

    def __init__(self, upscale=None):
        self.upscale = upscale

    def render(self, frame, grid, pieces=None, expected=None, motion=None, last_move=None,
               candidate=None, header=None, footer=None):
        s = self.upscale or (2.0 if frame.shape[1] < 1000 else 1.0)
        img = cv2.resize(frame, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR) if s != 1 else frame.copy()
        polys = {(c, r): grid.cell_to_image_poly(c, r) * s for r in range(8) for c in range(12)}
        ctr = {k: p.mean(axis=0) for k, p in polys.items()}
        size = {k: math.sqrt(abs(cv2.contourArea(p.astype(np.float32)))) for k, p in polys.items()}

        self._mat(img, grid, polys, s)
        self._moves(img, grid, polys, ctr, size, last_move, candidate)
        if pieces is not None:
            self._pieces(img, ctr, size, pieces, expected)
        self._coords(img, grid, ctr, size)
        self._status(img, motion, header, footer)
        return img

    def _mat(self, img, grid, polys, s):
        allp = np.concatenate(list(polys.values()))

        def draw(L, o):
            off = np.float32(o)
            for (c, r), p in polys.items():
                if c >= 8:
                    cv2.fillPoly(L, [(p - off).astype(np.int32)], CAPTURE_TINT, AA)
            for p in polys.values():
                cv2.polylines(L, [(p - off).astype(np.int32)], True, INK, 1, AA)
        overlay(img, (*allp.min(0) - 2, *allp.max(0) + 3), draw, 0.22)
        board = np.float32([polys[(0, 0)][0], polys[(7, 0)][1], polys[(7, 7)][2], polys[(0, 7)][3]])
        mat = grid.corners * s
        cv2.polylines(img, [mat.astype(np.int32)], True, INK_DIM, 1, AA)
        cv2.polylines(img, [board.astype(np.int32)], True, ACCENT, 3, AA)
        # capture slot numbers, small, top-left of each box
        for (c, r), p in polys.items():
            if c >= 8:
                q = p[0] * 0.8 + p[2] * 0.2
                text(img, str(grid.capture_slot_index(c, r)), _pt(q), 0.2 * s, INK_DIM, 1, "cm")

    def _coords(self, img, grid, ctr, size):
        """a-h and 1-8 just outside the board edge."""
        import chess
        h, w = img.shape[:2]
        for f in range(8):
            c1 = ctr[grid.square_cell(chess.square(f, 0))]
            c2 = ctr[grid.square_cell(chess.square(f, 1))]
            p = c1 + (c1 - c2) * 0.62
            pill(img, "abcdefgh"[f], _pt(np.clip(p, 14, [w - 14, h - 14])), 0.5, INK, PANEL, 0.7, 5)
        for r in range(8):
            c1 = ctr[grid.square_cell(chess.square(0, r))]
            c2 = ctr[grid.square_cell(chess.square(1, r))]
            p = c1 + (c1 - c2) * 0.62
            pill(img, str(r + 1), _pt(np.clip(p, 14, [w - 14, h - 14])), 0.5, INK, PANEL, 0.7, 5)

    def _moves(self, img, grid, polys, ctr, size, last_move, candidate):
        for mv, colour, dashed in ((last_move, MOVE, False), (candidate, CAND, True)):
            if not mv:
                continue
            a, b = mv["from"], mv["to"]
            layer = img.copy()
            for k in (a, b):
                cv2.fillPoly(layer, [polys[k].astype(np.int32)], colour, AA)
            blend(img, layer, 0.22 if dashed else 0.32)
            arrow(img, ctr[a], ctr[b], colour, thick=max(3, int(size[b] * 0.09)), head=int(size[b] * 0.32),
                  shorten=size[b] * 0.12, dashed=dashed)
            if mv.get("label"):
                pill(img, mv["label"], _pt(ctr[b] + np.float32([0, -size[b] * 0.62])), 0.5,
                     PANEL if dashed else INK, colour if dashed else PANEL, 0.85)

    def _pieces(self, img, ctr, size, pieces, expected):
        po, pw = pieces["p_occ"], pieces["p_white"]
        occ = pieces["occupied"]
        for (c, r), p in ctr.items():
            exp = None if expected is None else int(expected[r, c])
            rad = int(size[(c, r)] * 0.36)
            if occ[r, c]:
                ring = None
                if exp is not None and exp >= 0:
                    if exp == EMPTY:
                        ring = BAD
                    elif (exp == WHITE) != (pw[r, c] > 0.5) and abs(pw[r, c] - 0.5) > 0.2:
                        ring = WARN                                    # colour disagrees
                piece_ring(img, _pt(p), rad, float(pw[r, c]), float(po[r, c]), ring)
            elif exp is not None and exp > 0:
                dashed_circle(img, _pt(p), rad, BAD, max(2, rad // 6))

    def _status(self, img, motion, header, footer):
        h, w = img.shape[:2]
        bar = int(h * 0.055) + 10
        overlay(img, (0, 0, w, bar), lambda L, o: L.__setitem__(slice(None), PANEL), 0.72)
        if motion is not None:
            if motion.get("hand"):
                label, col = "HAND IN VIEW", WARN
            elif motion.get("moving"):
                label, col = "MOVING", WARN
            elif not motion.get("settled"):
                label, col = "SETTLING", CAND
            else:
                label, col = "STILL", GOOD
            cv2.circle(img, (bar // 2 + 4, bar // 2), bar // 5, col, -1, AA)
            text(img, label, (bar + 2, bar // 2), 0.55, col, 1, "lm", shadow=False)
            if motion.get("moving"):
                cv2.rectangle(img, (2, 2), (w - 3, h - 3), WARN, 3, AA)
        if header:
            x = w - 12
            for part in reversed(header):
                tw, _ = text(img, part, (x, bar // 2), 0.5, INK, 1, "rm", shadow=False)
                x -= tw + 22
        if footer:       # message in the middle of the status bar, never over the board
            msg, tone = footer if isinstance(footer, tuple) else (footer, "info")
            col = {"good": GOOD, "warn": WARN, "bad": BAD, "move": MOVE}.get(tone, INK)
            text(img, msg, (w // 2, bar // 2), 0.55, col, 1, "cm", shadow=False)


# ───────────────────────────── top-down board map ─────────────────────────────
class BoardMap:
    """Schematic top-down 12 x 8 map in mat orientation (same as the warped view)."""

    LIGHT = (205, 225, 238)
    DARK = (118, 140, 168)
    CAP = (228, 222, 214)
    BG = (34, 32, 30)

    def __init__(self, cell=56, margin=30, gap=16):
        self.cell, self.margin, self.gap = cell, margin, gap

    def _xy(self, c, r):
        x = self.margin + c * self.cell + (self.gap if c >= 8 else 0)
        return x, self.margin + r * self.cell

    def render(self, grid, pieces=None, expected=None, last_move=None, candidate=None, title=None, legend=True):
        import chess
        C, m, g = self.cell, self.margin, self.gap
        W = m * 2 + 12 * C + g
        H = m * 2 + 8 * C + (34 if legend else 0)
        img = np.full((H, W, 3), self.BG, np.uint8)
        dark_cells = set()
        for sq in chess.SQUARES:
            if (chess.square_file(sq) + chess.square_rank(sq)) % 2 == 0:
                dark_cells.add(grid.square_cell(sq))
        for r in range(8):
            for c in range(12):
                x, y = self._xy(c, r)
                fill = self.CAP if c >= 8 else (self.DARK if (c, r) in dark_cells else self.LIGHT)
                cv2.rectangle(img, (x, y), (x + C - 1, y + C - 1), fill, -1)
                if c >= 8:
                    cv2.rectangle(img, (x, y), (x + C - 1, y + C - 1), (190, 180, 168), 1)
                    text(img, str(grid.capture_slot_index(c, r)), (x + 4, y + 3), 0.32, (130, 122, 112), 1, "lt", False)

        def centre(cell):
            x, y = self._xy(*cell)
            return x + C / 2, y + C / 2

        for mv, colour, dashed in ((last_move, MOVE, False), (candidate, CAND, True)):
            if not mv:
                continue
            layer = img.copy()
            for k in (mv["from"], mv["to"]):
                x, y = self._xy(*k)
                cv2.rectangle(layer, (x, y), (x + C - 1, y + C - 1), colour, -1)
            blend(img, layer, 0.45 if not dashed else 0.3)

        if pieces is not None:
            po, pw, occ = pieces["p_occ"], pieces["p_white"], pieces["occupied"]
            for r in range(8):
                for c in range(12):
                    p = _pt(centre((c, r)))
                    exp = None if expected is None else int(expected[r, c])
                    rad = int(C * 0.3)
                    if occ[r, c]:
                        ring = BAD if exp == EMPTY else None
                        piece_disc(img, p, rad, float(pw[r, c]), float(po[r, c]), ring)
                    elif exp is not None and exp > 0:
                        dashed_circle(img, p, rad, BAD, 2)
        for mv, colour, dashed in ((last_move, MOVE, False), (candidate, CAND, True)):
            if mv:
                arrow(img, centre(mv["from"]), centre(mv["to"]), colour, 5, 16, C * 0.14, dashed)

        # edge coordinates
        for f in range(8):
            c, r = grid.square_cell(chess.square(f, 0))
            c2, r2 = grid.square_cell(chess.square(f, 1))
            x, y = centre((c, r))
            dx, dy = c - c2, r - r2
            text(img, "abcdefgh"[f], (int(x + dx * (C / 2 + m / 2)), int(y + dy * (C / 2 + m / 2))), 0.45, INK_DIM, 1, "cm", False)
        for rk in range(8):
            c, r = grid.square_cell(chess.square(0, rk))
            c2, r2 = grid.square_cell(chess.square(1, rk))
            x, y = centre((c, r))
            dx, dy = c - c2, r - r2
            text(img, str(rk + 1), (int(x + dx * (C / 2 + m / 2)), int(y + dy * (C / 2 + m / 2))), 0.45, INK_DIM, 1, "cm", False)
        if title:
            text(img, title, (W - m - 4 * C - g // 2 + 2 * C, m // 2), 0.42, INK_DIM, 1, "cm", False)

        if legend:
            y = H - 20
            x = m
            items = [("white", lambda p: piece_disc(img, p, 7, 1.0, 1.0)),
                     ("black", lambda p: piece_disc(img, p, 7, 0.0, 1.0)),
                     ("expected, not seen", lambda p: dashed_circle(img, p, 7, BAD, 2)),
                     ("not expected", lambda p: (piece_disc(img, p, 6, 0.5, 1.0), cv2.circle(img, p, 9, BAD, 2, AA))),
                     ("last move", lambda p: cv2.rectangle(img, (p[0] - 7, p[1] - 7), (p[0] + 7, p[1] + 7), MOVE, -1)),
                     ("detected", lambda p: cv2.rectangle(img, (p[0] - 7, p[1] - 7), (p[0] + 7, p[1] + 7), CAND, -1))]
            for label, icon in items:
                cv2.rectangle(img, (x - 3, y - 11), (x + 19, y + 11), self.LIGHT, -1, AA)
                icon((x + 8, y))
                tw, _ = text(img, label, (x + 26, y), 0.4, INK_DIM, 1, "lm", False)
                x += tw + 44
        return img
