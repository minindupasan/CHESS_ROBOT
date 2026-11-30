"""
Piece finder self-test (and training-data collection) - no ruler needed.

The robot moves one piece around its square by itself:
  1. picks it up from where it really stands (the last known position),
  2. puts it down a known offset from the square's centre - the camera closes the loop on the
     gripper markers, so where the jaws let go is measured, not assumed,
  3. parks where the empty-mat picture was taken and runs the piece finder,
  4. scores finder vs truth.
At the end the piece goes back to the square's centre.

Every trial also saves the raw camera picture with its label (piece_dataset/), so the same runs
collect training data for a learned piece detector later.
"""

import json
import math
import os
import random
import threading
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS_FILE = os.path.join(HERE, "locator_selftest.jsonl")
DATASET_DIR = os.path.join(HERE, "piece_dataset")

# offsets (toward the h-file, toward rank 8) in mm: the centre, then 8 around it; more trials are random
PATTERN_MM = 6.0
RANDOM_MAX_MM = 8.0


def _pattern(n, rng):
    d = PATTERN_MM / math.sqrt(2)
    base = [(0.0, 0.0), (PATTERN_MM, 0.0), (-PATTERN_MM, 0.0), (0.0, PATTERN_MM), (0.0, -PATTERN_MM),
            (d, d), (-d, d), (d, -d), (-d, -d)]
    out = base[:n]
    while len(out) < n:
        r, a = RANDOM_MAX_MM * math.sqrt(rng.random()), rng.random() * 2 * math.pi
        out.append((round(r * math.cos(a), 2), round(r * math.sin(a), 2)))
    return out


class LocatorSelfTest:
    def __init__(self, arm_fn, locator, frame_fn, gantry_fn):
        """arm_fn() -> ArmKinematics; locator: PieceLocator; frame_fn() -> latest raw picture;
        gantry_fn() -> the GantryLink in use."""
        self.arm_fn, self.loc, self.frame_fn, self.gantry_fn = arm_fn, locator, frame_fn, gantry_fn
        self.thread = None
        self.stop_flag = False
        self.status = {"running": False, "text": "idle", "trial": 0, "trials": 0}
        self.results = self._load()

    # ---------- results ----------
    @staticmethod
    def _load():
        out = []
        try:
            with open(RESULTS_FILE) as f:
                for line in f:
                    try:
                        out.append(json.loads(line))
                    except ValueError:
                        pass
        except OSError:
            pass
        return out[-500:]

    def _record(self, r):
        self.results = (self.results + [r])[-500:]
        with open(RESULTS_FILE, "a") as f:
            f.write(json.dumps(r) + "\n")

    def clear(self):
        if self.status["running"]:
            raise RuntimeError("the self-test is running")
        self.results = []
        try:
            os.remove(RESULTS_FILE)
        except OSError:
            pass

    def summary(self):
        errs = [r["err_mm"] for r in self.results if r.get("err_mm") is not None]
        if not errs:
            return {"n": 0, "failed": len(self.results)}
        by = {}
        for r in self.results:
            if r.get("err_mm") is not None:
                by.setdefault(r["piece"].lower(), []).append(r["err_mm"])
        return {"n": len(errs), "failed": len(self.results) - len(errs),
                "mean_mm": round(float(np.mean(errs)), 2), "median_mm": round(float(np.median(errs)), 2),
                "max_mm": round(float(np.max(errs)), 2),
                "within_2_5": sum(e <= 2.5 for e in errs),
                "by_piece": {k: {"n": len(v), "mean_mm": round(float(np.mean(v)), 2), "max_mm": round(float(np.max(v)), 2)}
                             for k, v in by.items()}}

    # ---------- control ----------
    def start(self, square, piece, trials=9, seed=None):
        if self.status["running"]:
            raise RuntimeError("the self-test is already running")
        g = self.gantry_fn()
        if g.busy_reason:
            raise RuntimeError(f"busy - {g.busy_reason}")
        st = g.status or {}
        if st.get("homed") != 7:
            raise RuntimeError("the robot is not homed - press Home all first")
        if self.loc.empty is None:
            raise RuntimeError("the piece finder has no empty-mat picture yet")
        ref = (self.loc.meta or {}).get("gantry")
        park = (self.arm_fn().cal or {}).get("park")
        if park and (not ref or max(abs(int(ref[0]) - int(park[0])), abs(int(ref[1]) - int(park[1]))) > 200):
            raise RuntimeError(f"the empty-mat picture was taken at {ref[:2] if ref else 'an unknown spot'}, not at the "
                               f"X+ park {list(park)}: clear the board and take the empty-mat picture again first")
        self.stop_flag = False
        self.status = {"running": True, "text": "starting", "trial": 0, "trials": int(trials),
                       "square": square, "piece": piece, "t0": time.time()}
        self.thread = threading.Thread(target=self._run, args=(square, piece, int(trials), seed), daemon=True)
        self.thread.start()

    def stop(self):
        self.stop_flag = True
        if self.status["running"]:
            self.status["text"] = "stopping after this trial (the piece goes back to the centre)"

    # ---------- the run ----------
    def _say(self, text):
        self.status["text"] = text
        print(f"  [selftest] {text}")

    def _board_vectors(self, arm):
        p0, pf, pr = (np.float64(arm.square_to_mat_mm(n)) for n in ("a1", "b1", "a2"))
        return (pf - p0) / np.linalg.norm(pf - p0), (pr - p0) / np.linalg.norm(pr - p0)

    def _released_at(self, arm, target_mm, desc):
        """Where the camera saw the jaws let go (mat mm, jaw point = the piece's centre), from the
        release's last camera reading; the target when there is none."""
        for e in reversed(arm.vision_log):
            if e.get("what") == desc and e.get("seen") and e.get("target"):
                return [float(target_mm[0]) + float(e["seen"][0]) - float(e["target"][0]),
                        float(target_mm[1]) + float(e["seen"][1]) - float(e["target"][1])], e.get("dist_mm")
        return [float(target_mm[0]), float(target_mm[1])], None

    def _move_piece(self, arm, square, piece, from_mm, to_mm):
        """Pick the piece standing at from_mm (mat mm) and put it down at to_mm. Returns the mm the
        camera saw it released at."""
        sq_mm = arm.square_to_mat_mm(square)
        sx, sy = arm.square_to_steps(square)

        def steps(m):
            dx, dy = arm._mm_delta_to_steps(sq_mm[0], sq_mm[1], m[0] - sq_mm[0], m[1] - sq_mm[1])
            return sx + dx, sy + dy

        from arm_kinematics import load_calibration
        arm.cal = load_calibration()
        zt = arm.travel_z()
        zg, zr = arm.heights(piece)
        fx, fy = steps(from_mm)
        tx, ty = steps(to_mm)
        rel = f"Self-test: release at {square}"
        wps = [
            {"action": "MOVE", "x": fx, "y": fy, "z": zt, "gripper": "OPEN", "desc": f"Self-test: hover above {square}", "mat": list(from_mm), "where": square},
            {"action": "MOVE", "x": fx, "y": fy, "z": zg, "gripper": "GRIP", "desc": f"Self-test: grip at {square}", "mat": list(from_mm), "where": square, "check": "grab"},
            {"action": "MOVE", "x": fx, "y": fy, "z": zt, "gripper": "GRIP", "desc": "Self-test: lift", "where": square},
            {"action": "MOVE", "x": tx, "y": ty, "z": zt, "gripper": "GRIP", "desc": f"Self-test: above the new spot on {square}", "mat": list(to_mm), "where": square + "*", "check": "carry"},
            {"action": "MOVE", "x": tx, "y": ty, "z": zr, "gripper": "OPEN", "desc": rel, "mat": list(to_mm), "where": square + "*"},
            {"action": "MOVE", "x": tx, "y": ty, "z": zt, "gripper": "OPEN", "desc": "Self-test: clear", "where": square + "*"},
        ]
        arm.execute_waypoints(wps)
        return self._released_at(arm, to_mm, rel)

    def _park_for_camera(self, arm):
        arm.park_for_camera()                        # X+ park, where the empty picture is taken

    def _save_sample(self, frame, label):
        if frame is None:
            return None
        os.makedirs(DATASET_DIR, exist_ok=True)
        name = time.strftime("%Y%m%d-%H%M%S") + f"-{label['square']}-{label['piece']}"
        cv2.imwrite(os.path.join(DATASET_DIR, name + ".jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(os.path.join(DATASET_DIR, name + ".json"), "w") as f:
            json.dump(label, f, indent=1)
        return name

    def _run(self, square, piece, trials, seed):
        from gantry import GantryError
        arm, g = self.arm_fn(), self.gantry_fn()
        g.busy_reason = "the piece finder self-test"
        rng = random.Random(seed)
        fv, rv = self._board_vectors(arm)
        sq_mm = np.float64(arm.square_to_mat_mm(square))
        at = [float(sq_mm[0]), float(sq_mm[1])]       # where the piece stands now (taken as the centre)
        run_id = time.strftime("%Y%m%d-%H%M%S")
        try:
            for n, (oh, o8) in enumerate(_pattern(trials, rng), 1):
                if self.stop_flag:
                    break
                self.status["trial"] = n
                target = (sq_mm + oh * fv + o8 * rv).tolist()
                self._say(f"trial {n}/{trials}: moving the {piece} to {oh:+.1f} mm toward h, {o8:+.1f} mm toward 8")
                at, fix_mm = self._move_piece(arm, square, piece, at, target)
                self._park_for_camera(arm)
                frame = self.frame_fn()
                r = self.loc.locate(sq_mm.tolist(), piece, debug=True)
                truth = np.float64(at) - sq_mm
                row = {"run": run_id, "t": time.time(), "square": square, "piece": piece, "trial": n,
                       "asked_board_mm": [round(oh, 2), round(o8, 2)],
                       "truth_mat": [round(v, 2) for v in at],
                       "truth_board_mm": [round(float(truth @ fv), 2), round(float(truth @ rv), 2)],
                       "release_fix_mm": fix_mm}
                if r.get("found") and r.get("mat"):
                    found = np.float64(r["mat"]) - sq_mm
                    row.update(found_mat=[round(float(v), 2) for v in r["mat"]],
                               found_board_mm=[round(float(found @ fv), 2), round(float(found @ rv), 2)],
                               err_mm=round(float(np.linalg.norm(np.float64(r["mat"]) - np.float64(at))), 2),
                               trusted=bool(r.get("trusted")))
                    self._say(f"trial {n}: error {row['err_mm']} mm")
                else:
                    row["fail"] = r.get("error") or r.get("why") or "not found"
                    self._say(f"trial {n}: finder failed - {row['fail']}")
                bp = self.loc._current_pose() or (self.loc.meta or {}).get("pose")
                row["sample"] = self._save_sample(frame, dict(row, pose=bp, gantry=(g.status or {}).get("pos")))
                self._record(row)
            if self.stop_flag:
                self._say("stopped - putting the piece back on the centre")
            else:
                self._say("putting the piece back on the centre")
            at, _ = self._move_piece(arm, square, piece, at, sq_mm.tolist())
            self._park_for_camera(arm)
            s = self.summary()
            self._say(f"done: {s.get('n', 0)} scored, average {s.get('mean_mm', '-')} mm, worst {s.get('max_mm', '-')} mm")
        except GantryError as e:
            self._say(f"stopped: {e}. The {piece} may be off its square's centre - check it before playing")
        except Exception as e:                       # never leave the robot marked busy
            self._say(f"stopped: {type(e).__name__}: {e}")
        finally:
            g.busy_reason = None
            self.status["running"] = False
