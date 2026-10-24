"""
Gantry Kinematics & Move Planner Module
Translates chess moves (e.g. 'e2 to e4') into waypoints for the 3-axis
Cartesian gantry (X / Y / Z steppers + servo gripper) and runs them on
firmware/chess_robot/chess_robot.ino through gantry.GantryLink.

All coordinates are machine positions in motor steps, measured from the
limit switches after homing. They come from the board calibration in
gantry_calibration.json, which the dashboard's Board calibration card writes
(jog over a1 / h8 / park, press "= here", Save).
"""

import json
import os
import time

import chess

import config

CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gantry_calibration.json")

DEFAULT_CALIBRATION = {
    "a1": [4000, 4000],       # centre of a1 (x, y steps)
    "h8": [26400, 26400],     # centre of h8
    "filesAlongY": False,     # True when files a..h run along the Y axis
    "zTravel": 0,             # Z that clears every piece while moving
    "zPick": 8000,            # Z to grab a piece
    "zPlace": None,           # Z to release a piece (None = same as zPick)
    "park": [1000, 1000],     # where the gripper waits between moves
    "grave0": None,           # centre of capture slot 0 (None = one square past rank 8)
}


def load_calibration():
    cal = dict(DEFAULT_CALIBRATION)
    try:
        with open(CAL_FILE) as f:
            cal.update({k: v for k, v in json.load(f).items() if k in DEFAULT_CALIBRATION})
    except (OSError, ValueError):
        pass
    return cal


def save_calibration(new):
    cal = load_calibration()
    cal.update({k: v for k, v in new.items() if k in DEFAULT_CALIBRATION})
    with open(CAL_FILE, "w") as f:
        json.dump(cal, f, indent=2)
    return cal


class ArmKinematics:
    def __init__(self, gantry=None):
        if gantry is None:
            from gantry import GantryLink
            gantry = GantryLink()
        self.gantry = gantry
        self.cal = load_calibration()

    # ---------- geometry ----------
    def _vectors(self):
        a1, h8 = self.cal["a1"], self.cal["h8"]
        dx, dy = (h8[0] - a1[0]) / 7.0, (h8[1] - a1[1]) / 7.0
        if self.cal["filesAlongY"]:
            return (0.0, dy), (dx, 0.0)       # file vector, rank vector
        return (dx, 0.0), (0.0, dy)

    def _cell(self, file_idx, rank_idx, origin=None):
        fv, rv = self._vectors()
        ox, oy = origin or self.cal["a1"]
        return (round(ox + file_idx * fv[0] + rank_idx * rv[0]),
                round(oy + file_idx * fv[1] + rank_idx * rv[1]))

    def square_to_steps(self, square_name_or_int):
        """Machine (x, y) in steps of a square's centre, e.g. 'e2' or chess.E2."""
        sq = chess.parse_square(square_name_or_int) if isinstance(square_name_or_int, str) else square_name_or_int
        return self._cell(chess.square_file(sq), chess.square_rank(sq))

    def capture_slot_to_steps(self, slot):
        """
        Capture boxes 0..31 sit in the 4 mat columns past rank 8 (see grid_mask):
        slot k is in column 8 + k // 8, row (file) k % 8.
        """
        slot = max(0, min(31, slot))
        if self.cal["grave0"]:
            return self._cell(slot % 8, slot // 8, origin=self.cal["grave0"])
        return self._cell(slot % 8, 8 + slot // 8)

    # ---------- planning ----------
    def generate_move_trajectory(self, board, move):
        """
        Plans the full pick-and-place sequence for `move` on `board` (the position
        BEFORE the move): captures go to the next free capture slot first, castling
        also moves the rook, then the gripper parks.

        Returns a list of waypoints:
            {"action": "MOVE", "x": steps, "y": steps, "z": steps, "gripper": "OPEN"|"GRIP", "desc": "..."}
        The gripper state applies once the gantry reaches the point.
        """
        self.cal = load_calibration()
        z_travel = self.cal["zTravel"]
        z_pick = self.cal["zPick"]
        z_place = self.cal["zPlace"] if self.cal["zPlace"] is not None else z_pick

        waypoints = []

        def pick(x, y, name):
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "OPEN", "desc": f"Hover above {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_pick, "gripper": "GRIP", "desc": f"Lower and GRIP piece at {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "GRIP", "desc": "Lift piece to safe travel height"})

        def place(x, y, name):
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "GRIP", "desc": f"Transit above {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_place, "gripper": "OPEN", "desc": f"Place and RELEASE piece at {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "OPEN", "desc": "Clear piece"})

        from_sq, to_sq = move.from_square, move.to_square
        from_name, to_name = chess.square_name(from_sq), chess.square_name(to_sq)
        print(f"\n[ArmKinematics] Planning move: {from_name} -> {to_name}")

        # STEP 1: captured piece -> next free capture slot
        if board.is_capture(move):
            if board.is_en_passant(move):
                cap_sq = chess.square(chess.square_file(to_sq), chess.square_rank(from_sq))
            else:
                cap_sq = to_sq
            slot = 32 - len(board.piece_map())   # pieces already off the board
            pick(*self.square_to_steps(cap_sq), chess.square_name(cap_sq))
            place(*self.capture_slot_to_steps(slot), f"capture slot {slot}")

        # STEP 2 + 3: the moving piece
        pick(*self.square_to_steps(from_sq), from_name)
        place(*self.square_to_steps(to_sq), to_name)
        if move.promotion:
            waypoints[-1]["desc"] += f" (promotion: swap it for a {chess.piece_name(move.promotion)} by hand)"

        # STEP 4: castling also moves the rook
        if board.is_castling(move):
            rook_from, rook_to = {
                chess.G1: (chess.H1, chess.F1), chess.C1: (chess.A1, chess.D1),
                chess.G8: (chess.H8, chess.F8), chess.C8: (chess.A8, chess.D8),
            }[to_sq]
            pick(*self.square_to_steps(rook_from), f"rook on {chess.square_name(rook_from)}")
            place(*self.square_to_steps(rook_to), chess.square_name(rook_to))

        # STEP 5: park
        px, py = self.cal["park"]
        waypoints.append({"action": "MOVE", "x": px, "y": py, "z": z_travel, "gripper": "OPEN", "desc": "Return to park position"})
        return waypoints

    # ---------- execution ----------
    def execute_waypoints(self, waypoints, on_step=None):
        """
        Runs the waypoints on the gantry, one command at a time. Z moves on its own:
        lifting happens before the XY move, lowering after it, so the gripper never
        drags across the pieces. Raises gantry.GantryError if the robot is not homed,
        rejects a command, alarms, or is stopped part-way.
        """
        from gantry import GantryError

        g = self.gantry
        g.wait_idle(timeout=30)
        st = g.status
        if st is None or st["homed"] != 7:
            raise GantryError("robot is not homed - press Home all on the dashboard first")

        z_travel = self.cal["zTravel"]
        grip = None
        for i, pt in enumerate(waypoints):
            if on_step:
                on_step(i, pt)
            print(f"  [{i + 1}/{len(waypoints)}] {pt['desc']} -> x {pt['x']} y {pt['y']} z {pt['z']} {pt['gripper']}")
            lifting = pt["z"] == z_travel
            if lifting:
                self._move(z=pt["z"])
            self._move(x=pt["x"], y=pt["y"])
            if not lifting:
                self._move(z=pt["z"])
            if pt["gripper"] != grip:
                g.grip("close" if pt["gripper"] == "GRIP" else "open")
                time.sleep(0.25)   # let the jaws settle before lifting
                grip = pt["gripper"]

    def _move(self, x=None, y=None, z=None):
        from gantry import GantryError

        want = [x, y, z]
        st = self.gantry.status
        if st and all(w is None or w == p for w, p in zip(want, st["pos"])):
            return
        self.gantry.move(x=x, y=y, z=z)
        pos = self.gantry.status["pos"]
        for axis, w, p in zip("XYZ", want, pos):
            if w is not None and w != p:
                raise GantryError(f"{axis} stopped at {p} instead of {w} (stopped, or outside max travel)")
