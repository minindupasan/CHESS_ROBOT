"""
Move detection from the overhead camera.

Two parts:

MotionMonitor
    Watches the warped mat for movement (a hand, the robot arm). The board is
    "settled" only after it has been still for `settle_s` seconds; a move is
    only judged on a settled board, never mid-move.

MoveDetector
    When the board settles after movement, compares what the camera sees with
    every position the game allows next:

        likelihood(position) = sum over the 64 squares of
                               log P(camera sees this square | position puts X here)

    where X is empty / white piece / black piece, and P comes from the piece
    detector's p_occ and p_white. "No move" is scored too. The best position
    wins; its probability against the others (softmax of the log-likelihoods)
    is the confidence. Because whole positions are compared, captures (a black
    piece replaced by a white one), castling (4 squares), en passant (the
    captured pawn vanishes from a third square) and promotion all come out
    naturally. Squares the best move still can't explain are reported, so a
    knocked-over or misplaced piece is noticed.
"""

import time
from collections import deque

import chess
import cv2
import numpy as np

EMPTY, WHITE, BLACK = 0, 1, 2
P_MIN = 0.03                         # never trust a square more than 97 %


class MotionMonitor:
    """Is anything moving over the board, or is a hand / the arm in view?

    Two independent cues:
      fast   frame-to-frame change (anything moving quickly)
      hand   compared with the last clean (settled) picture of the board, a
             large changed blob that touches the edge of the mat. Hands and
             the robot arm always reach in from outside; a piece never
             touches the mat edge. This catches a hand that moves slowly or
             holds still, which frame differences miss.
    The board is "settled" once neither cue has fired for `settle_s`. Something
    that stays put for `static_s` (a parked gripper, a bag on the table edge)
    is accepted into the clean picture so it can't block detection forever."""

    def __init__(self, settle_s=0.8, thr=4.0, frac_thr=0.004, static_s=4.0, cell_px=16):
        self.settle_s = settle_s
        self.static_s = static_s
        self.thr = thr                  # mean abs diff (grey levels) that counts as fast motion
        self.frac_thr = frac_thr        # or this share of pixels changing a lot
        self.cell_px = cell_px          # mat cell size in the monitor's small image
        self.prev = None
        self.bg = None                  # last clean picture of the board
        self.still_since = None
        self.calm_since = None          # no fast motion since
        self.moving = False
        self.hand = False
        self.level = 0.0
        self.history = deque(maxlen=60)

    def reset(self):
        self.prev = self.bg = None

    def _hand(self, lab):
        """Large changed blob touching the mat edge, compared with the clean picture.
        Uses colour (Lab), not just grey: skin is about as bright as a dark
        square but clearly more saturated."""
        d = lab.astype(np.int16) - self.bg.astype(np.int16)
        d -= np.median(d.reshape(-1, 3), axis=0).astype(np.int16)          # global light change
        dist = np.maximum(np.abs(d[..., 0]), 2 * (np.abs(d[..., 1]) + np.abs(d[..., 2])))
        mask = (dist > 24).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))   # join fragments
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))    # drop specks
        n, lab_img, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        h, w = mask.shape
        # a hand + forearm covers several squares and crosses the mat edge over
        # a real stretch; a piece moved along the edge file covers ~1 square
        big = 3.0 * self.cell_px ** 2
        contact_min = 0.5 * self.cell_px
        for i in range(1, n):
            if stats[i][4] < big:
                continue
            blob = lab_img == i
            contact = max(blob[:2].any(0).sum(), blob[-2:].any(0).sum(), blob[:, :2].any(1).sum(), blob[:, -2:].any(1).sum())
            if contact >= contact_min:
                return True
        return False

    def update(self, warped, now=None):
        """warped: the warped mat, BGR (grey also works, with grey-only hand checks)."""
        now = time.time() if now is None else now
        sw, sh = warped.shape[1] // 3, warped.shape[0] // 3
        small = cv2.GaussianBlur(cv2.resize(warped, (sw, sh), interpolation=cv2.INTER_AREA), (5, 5), 0)
        if small.ndim == 2:
            small = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
        lab = cv2.cvtColor(small, cv2.COLOR_BGR2LAB)
        gray = lab[..., 0]
        self.cell_px = sw / 12
        if self.prev is None or self.prev.shape != gray.shape:
            self.prev, self.bg = gray, lab
            self.still_since = self.calm_since = now
            return self.state(now)
        d = cv2.absdiff(gray, self.prev)
        self.prev = gray
        self.level = float(d.mean())
        frac = float((d > 25).mean())
        self.history.append(self.level)
        fast = self.level > self.thr or frac > self.frac_thr
        if fast:
            self.calm_since = now
        self.hand = self._hand(lab)
        if self.hand and now - self.calm_since >= self.static_s:
            self.bg = lab                                    # it has stopped for good: part of the scene
            self.hand = False
        self.moving = fast or self.hand
        if self.moving:
            self.still_since = now
        elif now - self.still_since >= self.settle_s:
            self.bg = lab                                    # clean, settled board
        return self.state(now)

    def state(self, now=None):
        now = time.time() if now is None else now
        still_for = 0.0 if self.still_since is None else now - self.still_since
        return {"moving": self.moving, "hand": self.hand, "settled": still_for >= self.settle_s,
                "still_for": round(still_for, 2), "level": round(self.level, 2)}


def layout_of(board, grid):
    """8 x 12 layout (EMPTY / WHITE / BLACK) a chess.Board puts on the mat cells.
    grid needs square_cell(square) -> (col, row)."""
    lay = np.zeros((8, 12), np.int8)
    for sq, pc in board.piece_map().items():
        c, r = grid.square_cell(sq)
        lay[r, c] = WHITE if pc.color == chess.WHITE else BLACK
    return lay


def observation_logp(p_occ, p_white):
    """log P(observation | cell holds EMPTY / WHITE / BLACK), 8 x 12 x 3."""
    po = np.clip(p_occ, P_MIN, 1 - P_MIN)
    pw = np.clip(p_white, 0.08, 0.92)          # colour is less certain than presence
    return np.log(np.stack([1 - po, po * pw, po * (1 - pw)], axis=-1))


def rank_moves(board, grid, p_occ, p_white, include_null=True, limit=None):
    """Rank every legal move (and 'no move') by how well it explains the camera.
    Returns a list of dicts sorted best first:
        {move (chess.Move or None), uci, san, logp, prob, unexplained [(col,row)], changed [(col,row)]}"""
    lp = observation_logp(p_occ, p_white)
    cur = layout_of(board, grid)
    region = np.zeros((8, 12), bool)
    region[:, :8] = True
    rows, cols = np.nonzero(region)

    def score(lay):
        return float(lp[rows, cols, lay[rows, cols]].sum())

    seen, cands = set(), []
    for mv in board.legal_moves:
        if mv.promotion and mv.promotion != chess.QUEEN:
            continue                                           # same look on the board: keep the queen
        b = board.copy(stack=False)
        b.push(mv)
        lay = layout_of(b, grid)
        key = lay.tobytes()
        if key in seen:
            continue
        seen.add(key)
        cands.append((score(lay), mv, lay))
    if include_null:
        cands.append((score(cur), None, cur))
    if not cands:
        return []
    logps = np.array([c[0] for c in cands])
    probs = np.exp(logps - logps.max())
    probs /= probs.sum()

    out = []
    obs = np.where(p_occ > 0.5, np.where(p_white > 0.5, WHITE, BLACK), EMPTY)
    strong = (p_occ > 0.8) | (p_occ < 0.2)
    for (lgp, mv, lay), pr in sorted(zip(cands, probs), key=lambda t: -t[0][0]):
        changed = [(int(c), int(r)) for r, c in zip(*np.nonzero((lay != cur) & region))]
        bad_occ = ((lay > 0) != (obs > 0)) & strong & region
        unexplained = [(int(c), int(r)) for r, c in zip(*np.nonzero(bad_occ))]
        out.append({"move": mv, "uci": mv.uci() if mv else None,
                    "san": board.san(mv) if mv else "no move",
                    "logp": round(float(lgp), 2), "prob": float(pr),
                    "changed": changed, "unexplained": unexplained})
        if limit and len(out) >= limit:
            break
    return out


class MoveDetector:
    """Turns settled board observations into move events for the side to move."""

    def __init__(self, min_conf=0.9, min_margin=3.0):
        # A move is accepted when it beats the runner-up by min_margin nats
        # (3.0 = e^3 = 20x more likely, ~95 % head to head) or its share of all
        # candidates is at least min_conf. The margin matters more: the share
        # is diluted by the ~30 legal moves even when the winner is clear.
        self.min_conf = min_conf
        self.min_margin = min_margin
        self.was_moving = False
        self.last_result = None          # last ranking made on a settled board
        self.event = None                # latest event dict, consumed by the game
        self.serial = 0
        self.pending_change = False      # something moved since the last judgement

    def update(self, motion, board, grid, piece_state):
        """Call every frame. Returns a new event dict when the board has settled
        after movement, else None."""
        if piece_state is None:
            return None
        if motion["moving"]:
            self.pending_change = True
            return None
        if not (motion["settled"] and self.pending_change):
            return None
        self.pending_change = False
        ranked = rank_moves(board, grid, piece_state["p_occ"], piece_state["p_white"], limit=6)
        if not ranked:
            return None
        best = ranked[0]
        self.last_result = ranked
        if best["move"] is None:
            kind = "unchanged" if not best["unexplained"] else "mismatch"
        else:
            margin = best["logp"] - ranked[1]["logp"] if len(ranked) > 1 else 99.0
            best["margin"] = round(margin, 2)
            sure = margin >= self.min_margin or best["prob"] >= self.min_conf
            kind = "move" if sure and not best["unexplained"] else "uncertain"
        self.serial += 1
        self.event = {"id": self.serial, "type": kind, "t": time.time(),
                      "best": _public(best), "candidates": [_public(c) for c in ranked[:5]]}
        return self.event

    def judge_now(self, board, grid, piece_state):
        """Rank immediately (used by the 'I moved' button)."""
        if piece_state is None:
            return []
        self.last_result = rank_moves(board, grid, piece_state["p_occ"], piece_state["p_white"], limit=6)
        self.pending_change = False
        return self.last_result


def _public(c):
    out = {k: c[k] for k in ("uci", "san", "prob", "logp", "changed", "unexplained")}
    if "margin" in c:
        out["margin"] = c["margin"]
    return out
