"""
Keeps the mat's position in the camera picture steady and up to date.

* find_board() (board_vision.py) gives the 4 mat corners from one frame.
* While nothing moves, the board is re-detected every `every_s` seconds.
  A new result that agrees with the current corners (within `jitter_px`) is
  averaged in (median of the last few), which removes the frame-to-frame
  wobble of a single detection.
* A result far from the current corners that repeats `confirm` times in a
  row means the camera really moved. With auto_jump=True it is taken; by
  default it is only flagged (`moved` = True) so the dashboard can ask for
  "Find board": mid-game, pieces covering squares can produce a consistent
  but wrong detection, and silently shifting the grid would be worse.
  One bad detection (a hand, a shadow, the robot arm) is always ignored.
* lock() freezes the corners (e.g. during a game, if you trust the mount).
"""

import time
from collections import deque

import numpy as np

from board_vision import find_board, rotations_for


class BoardTracker:
    def __init__(self, corners=None, rotation=0, every_s=3.0, jitter_px=6.0, confirm=3, auto_jump=False):
        self.corners = None if corners is None else np.float32(corners)
        self.rotation = int(rotation) % 4
        self.every_s = every_s
        self.jitter_px = jitter_px
        self.confirm = confirm
        self.locked = False
        self.auto_jump = auto_jump
        self.moved = False            # the board seems to have moved (not taken automatically)
        self.history = deque(maxlen=5)
        self.jumps = []
        self.last_try = 0.0
        self.last = None              # last find_board() result (message, squares, visible...)
        self.version = 0              # bumped whenever the corners change noticeably

    def _accept(self, corners, dark):
        valid = rotations_for(dark)
        if self.rotation not in valid:
            self.rotation = valid[0]
        changed = self.corners is None or np.abs(self.corners - corners).max() > 1.5
        self.corners = corners
        if changed:
            self.version += 1

    def detect_now(self, frame):
        """Force a detection and take it (the 'Find board' button)."""
        res = find_board(frame)
        self.last = res
        self.last_try = time.time()
        if res["ok"]:
            self.moved = False
            self.locked = False
            self.history.clear()
            self.jumps.clear()
            self.history.append(np.float32(res["corners"]))
            self._accept(np.float32(res["corners"]), res["dark_corners"])
        return res

    def update(self, frame, still=True, now=None):
        """Call every frame; re-detects only now and then, and only on a still board."""
        now = time.time() if now is None else now
        if self.locked:
            return False
        due = self.corners is None or (still and now - self.last_try >= self.every_s)
        if not due:
            return False
        self.last_try = now
        res = find_board(frame)
        if not res["ok"]:
            if self.corners is None:
                self.last = res
            return False
        c = np.float32(res["corners"])
        if self.corners is None:
            self.last = res
            self.history.append(c)
            self._accept(c, res["dark_corners"])
            return True
        dev = float(np.linalg.norm(c - self.corners, axis=1).max())
        if dev <= self.jitter_px:
            self.last = res
            self.jumps.clear()
            self.moved = False
            self.history.append(c)
            before = self.version
            self._accept(np.median(np.stack(self.history), axis=0).astype(np.float32), res["dark_corners"])
            return self.version != before
        # far away: camera moved, or a bad detection
        self.jumps.append(c)
        if len(self.jumps) >= self.confirm:
            spread = max(float(np.linalg.norm(j - self.jumps[-1], axis=1).max()) for j in self.jumps)
            if spread <= 3 * self.jitter_px and not self.auto_jump:
                self.moved = True
                self.jumps = self.jumps[-1:]
                return False
            if spread <= 3 * self.jitter_px:
                self.last = res
                self.history.clear()
                self.history.append(c)
                self.jumps.clear()
                self._accept(c, res["dark_corners"])
                return True
            self.jumps = self.jumps[-1:]
        return False

    def set_corners(self, corners):
        """Manual corners (dragged on the dashboard): keep them, stop re-detecting."""
        self.corners = np.float32(corners)
        self.locked = True
        self.history.clear()
        self.jumps.clear()
        self.version += 1

    def flip(self):
        self.rotation = (self.rotation + 2) % 4
        self.version += 1
