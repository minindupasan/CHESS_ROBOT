"""
Training-data collection for the piece detector: the robot labels its own photos.

Where the jaws let go is measured by the camera (gripper markers, closed loop), so a piece the
robot has put down is known to ~0.5 mm. A photo is only saved when EVERY piece on the board is
known that way, so each photo is fully labelled (no unlabelled pieces to confuse training).

  1. settle:  every piece is picked up and put back on its own square at a random offset
              (now all 32 are known; no photos yet - the hand-placed starting spots were not)
  2. shuffle: N times - one random piece goes to a random empty square (or stays on its own)
              at a random offset; the robot parks out of the camera's way; one photo, labelled
              with all pieces -> piece_dataset/
  3. restore: every piece goes back to its starting square, centred

Stop jumps to the restore. A missed grab stops the run and lists where every piece should be
(collect_state.json), so the board can be fixed by hand.
"""

import json
import os
import random
import threading
import time

import chess
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DATASET_DIR = os.path.join(HERE, "piece_dataset")
STATE_FILE = os.path.join(HERE, "collect_state.json")

MAX_OFFSET_MM = 8.0          # random offsets within this of the square's centre
MOVE_TO_OTHER_SQUARE = 0.7   # share of shuffle moves that go to another (empty) square


class PieceCollector:
    def __init__(self, arm_fn, locator, frame_fn, gantry_fn):
        self.arm_fn, self.loc, self.frame_fn, self.gantry_fn = arm_fn, locator, frame_fn, gantry_fn
        self.stop_flag = False
        self.status = {"running": False, "text": "idle", "phase": None, "done": 0, "total": 0, "photos": 0}
        self.known = {}             # square -> {"piece", "mat": [x, y] mm, "home": square, "exact": bool}

    # ---------- control ----------
    def start(self, fen, photos=200, seed=None):
        if self.status["running"]:
            raise RuntimeError("collection is already running")
        g = self.gantry_fn()
        if g.busy_reason:
            raise RuntimeError(f"busy - {g.busy_reason}")
        if (g.status or {}).get("homed") != 7:
            raise RuntimeError("the robot is not homed - press Home all first")
        if self.loc.empty is None:
            raise RuntimeError("the piece finder has no empty-mat picture: the robot parks where it was taken for each photo")
        board = chess.Board(fen)
        if not board.piece_map():
            raise RuntimeError("no pieces on the board")
        self.stop_flag = False
        self.status = {"running": True, "text": "starting", "phase": "settle", "done": 0,
                       "total": len(board.piece_map()) * 2 + int(photos), "photos": 0, "t0": time.time()}
        threading.Thread(target=self._run, args=(board, int(photos), seed), daemon=True).start()

    def stop(self):
        self.stop_flag = True
        if self.status["running"]:
            self.status["text"] = "stopping: putting every piece back on its starting square"

    # ---------- helpers ----------
    def _say(self, text):
        self.status["text"] = text
        print(f"  [collect] {text}")

    def _save_state(self):
        with open(STATE_FILE, "w") as f:
            json.dump({"t": time.time(), "pieces": self.known}, f, indent=1)

    def _steps(self, arm, sq, m):
        sx, sy = arm.square_to_steps(sq)
        c = arm.square_to_mat_mm(sq)
        dx, dy = arm._mm_delta_to_steps(c[0], c[1], m[0] - c[0], m[1] - c[1])
        return sx + dx, sy + dy

    def _released_at(self, arm, target_mm, desc):
        for e in reversed(arm.vision_log):
            if e.get("what") == desc and e.get("seen") and e.get("target"):
                return [float(target_mm[0]) + float(e["seen"][0]) - float(e["target"][0]),
                        float(target_mm[1]) + float(e["seen"][1]) - float(e["target"][1])]
        return [float(target_mm[0]), float(target_mm[1])]

    def _move(self, arm, src, dst, dst_mm):
        """Moves the piece on square src to dst_mm (mat mm) on square dst; updates self.known."""
        from arm_kinematics import load_calibration
        p = self.known[src]
        arm.cal = load_calibration()
        zt = arm.travel_z()
        zg, zr = arm.heights(p["piece"])
        fx, fy = self._steps(arm, src, p["mat"])
        tx, ty = self._steps(arm, dst, dst_mm)
        rel = f"Collect: release on {dst}"
        arm.execute_waypoints([
            {"action": "MOVE", "x": fx, "y": fy, "z": zt, "gripper": "OPEN", "desc": f"Collect: hover above {src}", "mat": list(p["mat"]), "where": src},
            {"action": "MOVE", "x": fx, "y": fy, "z": zg, "gripper": "GRIP", "desc": f"Collect: grip on {src}", "mat": list(p["mat"]), "where": src, "check": "grab"},
            {"action": "MOVE", "x": fx, "y": fy, "z": zt, "gripper": "GRIP", "desc": "Collect: lift", "where": src},
            {"action": "MOVE", "x": tx, "y": ty, "z": zt, "gripper": "GRIP", "desc": f"Collect: above {dst}", "mat": list(dst_mm), "where": dst + "*", "check": "carry"},
            {"action": "MOVE", "x": tx, "y": ty, "z": zr, "gripper": "OPEN", "desc": rel, "mat": list(dst_mm), "where": dst + "*"},
            {"action": "MOVE", "x": tx, "y": ty, "z": zt, "gripper": "OPEN", "desc": "Collect: clear", "where": dst + "*"},
        ])
        del self.known[src]
        self.known[dst] = dict(p, mat=self._released_at(arm, dst_mm, rel), exact=True)
        self._save_state()

    def _offset(self, arm, sq, rng, mx=MAX_OFFSET_MM):
        c = np.float64(arm.square_to_mat_mm(sq))
        r, a = mx * np.sqrt(rng.random()), rng.random() * 2 * np.pi
        return (c + [r * np.cos(a), r * np.sin(a)]).tolist()

    def _park(self, arm):
        arm.park_for_camera()                        # X+ park, where the empty picture is taken

    def _photo(self, run_id, n):
        frame = self.frame_fn()
        if frame is None:
            return
        os.makedirs(DATASET_DIR, exist_ok=True)
        name = f"{run_id}-{n:04d}"
        bp = self.loc._current_pose() or (self.loc.meta or {}).get("pose")
        label = {"complete": True, "run": run_id, "t": time.time(), "pose": bp,
                 "gantry": (self.gantry_fn().status or {}).get("pos"),
                 "size": [int(frame.shape[1]), int(frame.shape[0])],
                 "pieces": [{"square": sq, "piece": p["piece"], "mat": [round(v, 2) for v in p["mat"]]}
                            for sq, p in sorted(self.known.items())]}
        cv2.imwrite(os.path.join(DATASET_DIR, name + ".jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(DATASET_DIR, name + ".json"), "w") as f:
            json.dump(label, f, indent=1)
        self.status["photos"] += 1

    def _restore(self, arm):
        """Every piece back to its starting square, centred (a piece whose square is taken waits;
        a cycle is broken through any empty square)."""
        self.status["phase"] = "restore"
        for _ in range(200):
            away = [sq for sq, p in self.known.items() if sq != p["home"]
                    or np.hypot(*(np.float64(p["mat"]) - arm.square_to_mat_mm(sq))) > 1.0]
            if not away:
                return True
            free = [sq for sq in away if self.known[sq]["home"] == sq or self.known[sq]["home"] not in self.known]
            if free:
                sq = free[0]
                home = self.known[sq]["home"]
                self._say(f"putting the {self.known[sq]['piece']} from {sq} back on {home}")
                self._move(arm, sq, home, list(arm.square_to_mat_mm(home)))
            else:                                    # a cycle: park one piece on an empty square
                sq = away[0]
                empty = next(chess.square_name(s) for s in range(64) if chess.square_name(s) not in self.known
                             and chess.square_name(s) not in {p["home"] for p in self.known.values()})
                self._move(arm, sq, empty, list(arm.square_to_mat_mm(empty)))
        return False

    # ---------- the run ----------
    def _run(self, board, photos, seed):
        from gantry import GantryError
        arm, g = self.arm_fn(), self.gantry_fn()
        g.busy_reason = "collecting piece photos"
        rng = random.Random(seed)
        run_id = time.strftime("%Y%m%d-%H%M%S")
        self.known = {chess.square_name(s): {"piece": p.symbol(), "mat": list(arm.square_to_mat_mm(s)),
                                             "home": chess.square_name(s), "exact": False}
                      for s, p in board.piece_map().items()}
        try:
            # 1. settle: every piece re-placed on its own square, now known exactly
            order = list(self.known)
            rng.shuffle(order)
            for sq in order:
                if self.stop_flag:
                    break
                self._say(f"settling {len([1 for p in self.known.values() if p['exact']]) + 1}/{len(order)}: the {self.known[sq]['piece']} on {sq}")
                self._move(arm, sq, sq, self._offset(arm, sq, rng))
                self.status["done"] += 1
            # 2. shuffle + photos
            self.status["phase"] = "shuffle"
            n = 0
            while n < photos and not self.stop_flag:
                src = rng.choice(list(self.known))
                empties = [chess.square_name(s) for s in range(64) if chess.square_name(s) not in self.known]
                dst = rng.choice(empties) if empties and rng.random() < MOVE_TO_OTHER_SQUARE else src
                self._say(f"photo {n + 1}/{photos}: the {self.known[src]['piece']} {src} -> {dst}")
                self._move(arm, src, dst, self._offset(arm, dst, rng))
                self._park(arm)
                n += 1
                self._photo(run_id, n)
                self.status["done"] += 1
            # 3. restore
            self._say("putting every piece back on its starting square")
            ok = self._restore(arm)
            self._park(arm)
            self._say(f"done: {self.status['photos']} labelled photos in piece_dataset/"
                      + ("" if ok else " - some pieces may not be home, check the board"))
        except GantryError as e:
            self._say(f"stopped: {e}. Where every piece should be: collect_state.json - fix the board by hand")
        except Exception as e:
            self._say(f"stopped: {type(e).__name__}: {e}. Where every piece should be: collect_state.json")
        finally:
            g.busy_reason = None
            self.status["running"] = False
