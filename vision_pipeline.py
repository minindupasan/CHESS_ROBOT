"""
Overhead-camera vision pipeline: one object the game server feeds frames to.

    frame ─► BoardTracker ──► corners ─► PieceDetector.warp ─► MotionMonitor
                                              │                     │
                                              ▼                     ▼
                                       PieceDetector.update   (still / moving)
                                              │                     │
                                              └──► MoveDetector ◄───┘
                                                        │
                                                        ▼
                                              move events for the game

Usage
    vp = VisionPipeline()
    vp.process(frame)                    # every frame (thread-safe)
    vp.set_position(board)               # the game's chess.Board, after every move
    vp.calibrate()                       # on the starting position (or any known one)
    ev = vp.pop_event()                  # {"type": "move", "best": {"uci": ...}} etc.
    jpg = vp.render_camera(); vp.render_map()
"""

import threading
import time
from collections import deque

import chess
import cv2
import numpy as np

from board_tracker import BoardTracker
from grid_mask import GridMask
from move_detector import BLACK, EMPTY, WHITE, MotionMonitor, MoveDetector, layout_of, rank_moves
from piece_detector import PieceDetector
from vision_overlay import BoardMap, CameraOverlay


class VisionPipeline:
    def __init__(self, corners=None, rotation=0, settle_s=0.8, min_conf=0.9, redetect_s=3.0):
        self.tracker = BoardTracker(corners, rotation, every_s=redetect_s)
        self.detector = PieceDetector()
        self.motion = MotionMonitor(settle_s=settle_s)
        self.moves = MoveDetector(min_conf=min_conf)
        self.cam_overlay = CameraOverlay()
        self.board_map = BoardMap()
        self.lock = threading.RLock()
        self.board = chess.Board()
        self.grid = None
        self._version = -1
        self.frame = None
        self.warped = None
        self.motion_state = {"moving": False, "hand": False, "settled": False, "still_for": 0.0, "level": 0.0}
        self.pieces = None
        self.events = deque(maxlen=20)
        self.last_move = None              # {"from": (c,r), "to": (c,r), "label": ...}
        self.needs_calibration = True
        self.message = "Waiting for the board."
        self._times = deque(maxlen=30)
        if corners is not None:
            self._geometry()

    # ------------------------------------------------------------ geometry
    def _geometry(self):
        c = self.tracker.corners
        self.grid = GridMask(c, self.tracker.rotation)
        self.detector.set_corners(c)
        if self._version >= 0 and self.detector.calibrated:
            # small refinements keep the calibration; a real jump asks for a new one
            if self._last_corners is not None and np.abs(self._last_corners - c).max() > 12:
                self.needs_calibration = True
                self.message = "The board moved in the picture: calibrate again on a known position."
        if not self.detector.calibrated:
            self.message = "Board found. Set up the start position and press Capture baseline."
        self._last_corners = c.copy()
        self._version = self.tracker.version
        self.motion.reset()

    _last_corners = None
    _learn_pending = False

    def find_board(self, frame=None):
        with self.lock:
            frame = self.frame if frame is None else frame
            if frame is None:
                return {"ok": False, "message": "No camera frame yet."}
            res = self.tracker.detect_now(frame)
            if res["ok"]:
                self._geometry()
            self.message = res["message"]
            return res

    def set_corners(self, corners):
        """Corners set by hand on the dashboard."""
        with self.lock:
            self.tracker.set_corners(corners)
            self._geometry()

    def flip(self):
        with self.lock:
            self.tracker.flip()
            if self.tracker.corners is not None:
                self._geometry()
                self.needs_calibration = True

    # ------------------------------------------------------------ game state
    def set_position(self, board, last_move=None):
        """Tell the pipeline the position the game is in now (after a confirmed move)."""
        with self.lock:
            self.board = board.copy(stack=False) if hasattr(board, "copy") else chess.Board(board)
            if last_move is not None and self.grid is not None:
                mv = chess.Move.from_uci(last_move) if isinstance(last_move, str) else last_move
                self.last_move = {"from": self.grid.square_cell(mv.from_square),
                                  "to": self.grid.square_cell(mv.to_square)}
            if self.detector.calibrated and self.grid is not None:
                self.detector.sync(self.expected_layout())
                self._learn_pending = True
            self.moves.pending_change = False

    def expected_layout(self):
        """8 x 12: what the game says is on the 8 x 8 board; capture area unknown (-1)."""
        lay = layout_of(self.board, self.grid).astype(np.int8)
        lay[:, 8:] = -1
        return lay

    def calibrate(self, capture_empty=None):
        """Learn the empty squares and the pieces from the current position.
        capture_empty: True = the capture area is empty (start of a game);
        default: True for the starting position, else the detector's own belief."""
        with self.lock:
            if self.warped is None or self.grid is None:
                raise RuntimeError("No board yet: find the board first.")
            lay = layout_of(self.board, self.grid).astype(np.int8)
            if capture_empty is None:
                capture_empty = self.board.board_fen() == chess.STARTING_BOARD_FEN or not self.detector.calibrated
            if capture_empty:
                lay[:, 8:] = EMPTY
            else:
                st = self.detector.state()
                lay[:, 8:] = np.where(st["occupied"][:, 8:], np.where(st["p_white"][:, 8:] > 0.5, WHITE, BLACK), EMPTY)
            self.pieces = self.detector.calibrate(self.warped, lay)
            self.needs_calibration = False
            sep = self.detector.separation
            self.message = (f"Calibrated on {int((lay[:, :8] > 0).sum())} pieces."
                            + (f" Piece/empty separation {min(sep, 99):.1f}x" if sep else "")
                            + (" (weak: improve the light)" if sep and sep < 1.5 else "")
                            + (f" Top marks seen on {self.detector.marks[0]} / {self.detector.marks[1]} black pieces on dark squares."
                               if self.detector.marks and self.detector.marks[1] else ""))
            return {"ok": True, "separation": sep, "thr": self.detector.thr, "message": self.message}

    # ------------------------------------------------------------ per frame
    def process(self, frame, now=None):
        now = time.time() if now is None else now
        with self.lock:
            self.frame = frame
            self._times.append(now)
            still = not self.motion_state["moving"]
            # before calibration there is nothing to protect: follow the board freely
            self.tracker.auto_jump = not self.detector.calibrated
            if self.tracker.update(frame, still=still and self.motion_state["settled"], now=now) or \
                    (self.tracker.corners is not None and self.tracker.version != self._version):
                self._geometry()
            if self.grid is None:
                self.message = (self.tracker.last or {}).get("message", "Looking for the board…")
                return None
            self.warped = self.detector.warp(frame)
            self.motion_state = self.motion.update(self.warped, now)
            if not self.detector.calibrated:
                return None
            # while a hand is over the board, follow it only loosely
            alpha = 0.15 if self.motion_state["moving"] else 0.5
            self.pieces = self.detector.update(self.warped, alpha=alpha, still=self.motion_state["settled"])
            if self._learn_pending and self.motion_state["settled"]:
                # first quiet moment after a confirmed move: squares that just
                # became empty teach the detector their own empty look
                if not self.moves.pending_change:
                    self.detector.learn_empty(self.expected_layout())
                self._learn_pending = False
            ev = self.moves.update(self.motion_state, self.board, self.grid, self.pieces)
            if ev is not None:
                self.events.append(ev)
            return ev

    def pop_event(self):
        with self.lock:
            return self.events.popleft() if self.events else None

    def judge_now(self):
        """Rank the legal moves against the current picture (the 'I moved' button)."""
        with self.lock:
            if self.pieces is None:
                return []
            return [{k: c[k] for k in ("uci", "san", "prob", "logp", "changed", "unexplained")}
                    for c in self.moves.judge_now(self.board, self.grid, self.pieces)]

    # ------------------------------------------------------------ reporting
    @property
    def fps(self):
        t = self._times
        return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 and t[-1] > t[0] else 0.0

    def observed_layout(self):
        if self.pieces is None:
            return None
        occ, pw = self.pieces["occupied"], self.pieces["p_white"]
        return np.where(occ, np.where(pw > 0.5, WHITE, BLACK), EMPTY).astype(np.int8)

    def report(self):
        """JSON-friendly summary for the dashboard."""
        with self.lock:
            if self.tracker.moved:
                self.message = "The board seems to have moved in the picture: press Find board, then Calibrate."
            out = {"board_found": self.grid is not None, "calibrated": self.detector.calibrated,
                   "board_moved": self.tracker.moved, "locked": self.tracker.locked,
                   "needs_calibration": self.needs_calibration, "message": self.message,
                   "motion": self.motion_state, "fps": round(self.fps, 1),
                   "rotation": self.tracker.rotation}
            if self.pieces is None or self.grid is None:
                return out
            obs, exp = self.observed_layout(), self.expected_layout()
            cells = []
            for r in range(8):
                for c in range(12):
                    cells.append({"c": c, "r": r, "obs": int(obs[r, c]), "exp": int(exp[r, c]),
                                  "p": round(float(self.pieces["p_occ"][r, c]), 2),
                                  "w": round(float(self.pieces["p_white"][r, c]), 2)})
            board = (slice(None), slice(0, 8))
            miss = (exp[board] > 0) & (obs[board] == EMPTY)
            extra = (exp[board] == EMPTY) & (obs[board] > 0)
            wrong = (exp[board] > 0) & (obs[board] > 0) & (exp[board] != obs[board])

            def names(mask):
                return [self.grid.square_name(int(c), int(r)) for r, c in zip(*np.nonzero(mask))]

            out.update({"cells": cells, "seen": int((obs[board] > 0).sum()),
                        "seen_white": int((obs[board] == WHITE).sum()), "seen_black": int((obs[board] == BLACK).sum()),
                        "expected": int((exp[board] > 0).sum()), "captured_seen": int((obs[:, 8:] > 0).sum()),
                        "missing": names(miss), "extra": names(extra), "wrong_colour": names(wrong),
                        "agrees": not (miss.any() or extra.any()),
                        "last_event": self.moves.event})
            return out

    def _candidate_arrow(self):
        ev = self.moves.event
        if not ev or ev["type"] not in ("move", "uncertain") or not ev["best"]["uci"]:
            return None
        mv = chess.Move.from_uci(ev["best"]["uci"])
        return {"from": self.grid.square_cell(mv.from_square), "to": self.grid.square_cell(mv.to_square),
                "label": f'{ev["best"]["san"]}  {ev["best"]["prob"] * 100:.0f}%'}

    def clear_candidate(self):
        with self.lock:
            if self.moves.event:
                self.moves.event["consumed"] = True

    def render_camera(self, show_candidate=True):
        with self.lock:
            if self.frame is None:
                return None
            if self.grid is None:
                img = self.frame.copy()
                self.cam_overlay._status(img, None, None, (self.message, "warn"))
                return img
            exp = self.expected_layout() if self.detector.calibrated else None
            cand = self._candidate_arrow() if show_candidate and not (self.moves.event or {}).get("consumed") else None
            header = [f"{self.fps:4.1f} fps"]
            footer = None
            if self.pieces is not None:
                obs = self.observed_layout()
                header.insert(0, f"{int((obs[:, :8] == WHITE).sum())} white  {int((obs[:, :8] == BLACK).sum())} black")
            if self.needs_calibration:
                footer = ("Set up the start position and press Calibrate", "warn")
            elif cand:
                footer = (f"Detected {cand['label']}", "move")
            return self.cam_overlay.render(self.frame, self.grid, self.pieces, exp, self.motion_state,
                                           self.last_move, cand, header, footer)

    def render_map(self):
        with self.lock:
            if self.grid is None:
                return None
            exp = self.expected_layout() if self.detector.calibrated else None
            cand = self._candidate_arrow() if not (self.moves.event or {}).get("consumed") else None
            return self.board_map.render(self.grid, self.pieces, exp, self.last_move, cand)
