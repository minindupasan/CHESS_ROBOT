"""
Chess Game Server v3 - Button-Confirm Mode + Gantry Dashboard
================================================================
Human presses "I moved" on the dashboard after making their move on the board.
This eliminates false detections from camera noise/wobble.
Stockfish answers, and the 3-axis gantry (firmware/chess_robot) plays its move.

The server owns the Arduino's serial port. The webapp (webapp/: the game at /, the
admin page at /admin) plays, controls, tests and calibrates the robot through it.

Run on Raspberry Pi (or any computer):
    python3 game_server.py                 # auto-detects the Arduino and camera
    python3 game_server.py --sim           # the 3D world simulator (sim/world.py; dashboard: 3D twin)
    python3 game_server.py --no-camera     # type moves instead of detecting them
    python3 game_server.py --serial /dev/ttyUSB0 --camera 1 --port 8080

Open browser:
    http://<PI_IP>:8080
"""

import argparse
import json
import os
import queue
import sys
import threading
import math
import time
from http.server import BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from http.server import HTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np
import chess

from grid_mask import GridMask, save_corners, load_corners, load_rotation, COLS, ROWS, BOARD_COLS
from board_vision import find_board, OccupancyModel, rotations_for, A1_CORNER
from piece_tracker import PieceTracker
import config
import credit
from chess_engine import ChessGame
from arm_kinematics import ArmKinematics, follow_uno_calibration, load_calibration, save_calibration
from gantry import GantryLink, GantryError
from twin import Twin, SimFeed, WEB_DIR
from calib_runner import CalibRunner, aruco_detect, aruco_draw
from gripper_tracker import GripperTracker
from vision_calibrate import VisionCalibrator

PORT = 8080
HERE = os.path.dirname(os.path.abspath(__file__))
WEBAPP = os.path.join(HERE, "webapp")                           # CSE Chess: player at /, admin panel at /admin
STATIC_TYPES = {".css": "text/css; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                ".svg": "image/svg+xml", ".png": "image/png", ".json": "application/json"}

# Force unbuffered stdout
sys.stdout.reconfigure(line_buffering=True)

# ───── Shared state ─────
state = {
    "jpeg_mask": None,
    "jpeg_raw": None,
    "warp": None,
    "heatmap": None,
    "fps": 0.0,
    "camera": "searching...",
    "phase": "INIT",
    "status_text": "Initializing...",
    "move_log": [],
    "engine_move": None,
    "arm_waypoints": [],
    "arm_step": 0,
    "detected_uci": "",
    "top_candidates": [],   # top-5 move candidates from diff analysis
}

# Signals from the dashboard buttons
human_moved = [False]          # "I moved"
confirmed_move_uci = [None]    # "Confirm move X"
arm_choice = [None]            # "resume" / "skip" after an arm error
game_gen = [0]                 # bumped by "New game"

corners = load_corners().copy()
rotation = [load_rotation()]
lock = threading.Lock()

grid = GridMask(corners, rotation[0])
tracker = PieceTracker(grid)
occ_model = OccupancyModel()
vision = {"detect": None, "occ": None}   # last board detection, live piece tracking
latest_frame = [None]
engine = None
arm = None
gantry = None
twin = None                # twin.Twin: sim / real mode, 3D pose, cell navigation
calib = CalibRunner()      # gantry_calibrate.py, run from the admin panel
server_port = [PORT]


def _gantry_pos():
    st = gantry.status if gantry is not None else None
    return st["pos"] if st else None


# camera check of the jaws before each pick / drop: every gripper marker in view, as one rigid body
gripper_vision = GripperTracker(lambda: latest_frame[0], pos_fn=_gantry_pos)


# where each piece really stands, before the robot grabs it (piece_locator.py)
from piece_locator import PieceLocator
piece_locator = PieceLocator(lambda: latest_frame[0], pos_fn=_gantry_pos)

# piece finder self-test: the robot moves one piece to known offsets and scores the finder (locator_selftest.py)
from locator_selftest import LocatorSelfTest
selftest = LocatorSelfTest(lambda: arm if arm is not None else twin.arm, piece_locator,
                           lambda: latest_frame[0], lambda: gantry)


def real_pieces():
    """The piece locator, on the real robot with the live camera only."""
    if twin is None or twin.mode != "real" or camera_file[0] or not camera_enabled[0]:
        return None
    return piece_locator


def real_vision():
    """The camera check, on the real robot with the live camera only."""
    if twin is None or twin.mode != "real" or camera_file[0] or not camera_enabled[0]:
        return None
    return gripper_vision


_cam_cal = [None]


def cam_cal():
    if _cam_cal[0] is None:
        _cam_cal[0] = VisionCalibrator(twin.arm, gantry, gripper_vision)
    return _cam_cal[0]


def aruco_calib_file():
    if twin is not None and twin.mode == "sim":
        from sim import world as sw
        return os.path.join(sw.ROOT, twin.world.cfg["camera"]["calib"])
    return os.path.join(HERE, "camera_calib.npz")


def busy_why():
    """Why manual commands are refused right now (None = free)."""
    if calib.running:
        return "the gantry calibration is running"
    return gantry.busy_reason
camera_gen = [0]           # bumped when the camera source changes (mode switch)
latest_warped = [None]
camera_enabled = [True]
camera_index = [None]
camera_file = [None]       # --camera-file: replay a picture instead of a camera (testing)


def keep_corners():
    """Saves the grid corners - for the real camera only (sim mode keeps them in memory)."""
    if twin is None or twin.mode != "sim":
        save_corners(corners, rotation[0])


def on_mode(mode):
    """After a sim / real switch: the other camera, its grid corners and board side."""
    with lock:
        if mode == "sim":
            corners[:] = twin.sim_corners()
            rotation[0] = twin.sim_rotation()
        else:
            corners[:] = load_corners()
            rotation[0] = load_rotation()
    occ_model.thr = None
    vision["occ"] = None
    tracker.baseline = None
    camera_gen[0] += 1
    if arm is not None:
        arm.rotation_fn = twin.rotation
    state["status_text"] = ("Simulator: " if mode == "sim" else "Real robot: ") + state["status_text"].split(": ", 1)[-1]


class Restart(Exception):
    """Raised inside the game loop when the dashboard starts a new game."""


def wait_while(cond, gen):
    while cond():
        if game_gen[0] != gen:
            raise Restart
        time.sleep(0.2)


def has_camera():
    return camera_enabled[0] and latest_warped[0] is not None


# ───── Camera ─────
class StillCamera:
    """A picture or video file that behaves like a camera (loops, ~30 fps)."""
    def __init__(self, path):
        self.path, self.cap = path, cv2.VideoCapture(path)
    def read(self):
        time.sleep(1 / 30)
        ok, frame = self.cap.read()
        if not ok:                      # end of the file: start over
            self.cap.release()
            self.cap = cv2.VideoCapture(self.path)
            ok, frame = self.cap.read()
        return ok, frame
    def release(self):
        self.cap.release()


def camera_size():
    """The picture size the camera lens calibration was made at (fallback: config)."""
    try:
        z = np.load(os.path.join(HERE, "camera_calib.npz"))
        if "size" in z.files:
            return int(z["size"][0]), int(z["size"][1])
    except Exception:
        pass
    return getattr(config, "CAMERA_WIDTH", 1280), getattr(config, "CAMERA_HEIGHT", 720)


def open_camera():
    if twin is not None and twin.mode == "sim" and not camera_file[0]:
        if twin.cam is None:
            state["camera"] = f"no simulated camera ({twin.cam_error or 'Blender?'})"
            return None
        state["camera"] = "simulated camera (Blender)"
        return SimFeed(twin.cam)
    if camera_file[0]:
        state["camera"] = f"file {os.path.basename(camera_file[0])}"
        return StillCamera(camera_file[0])
    backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY
    fixed = camera_index[0] is not None
    w, h = camera_size()           # the lens calibration (camera_calib.npz) only fits this size
    fallback = None                # first camera that works, if none gives the calibrated size
    for idx in ([camera_index[0]] if fixed else [0, 1, 2, 3, 4]):
        cap = cv2.VideoCapture(idx, backend)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                ok, f = cap.read()
                got = (f.shape[1], f.shape[0]) if ok and f is not None else (0, 0)
                print(f"[Camera] camera {idx}: asked {w} x {h}, got {got[0]} x {got[1]}")
                if got == (w, h) or fixed:
                    if fallback:
                        fallback[1].release()
                    state["camera"] = f"camera {idx} ({got[0]} x {got[1]})" + ("" if got == (w, h) else " - not the calibrated size!")
                    return cap
                if fallback is None:   # e.g. the laptop's own camera: keep looking for the board camera
                    fallback = (idx, cap, got)
                    continue
        cap.release()
    if fallback:
        idx, cap, got = fallback
        state["camera"] = f"camera {idx} ({got[0]} x {got[1]}) - not the calibrated size!"
        return cap
    return None


def capture_loop():
    cap = None
    gen = camera_gen[0]
    n, t0 = 0, time.time()
    while True:
        if cap is not None and gen != camera_gen[0]:        # sim <-> real: other camera
            cap.release(); cap = None
        if cap is None:
            gen = camera_gen[0]
            cap = open_camera()
            if cap is None:
                state["camera"] = "NO CAMERA - check USB"
                time.sleep(2)
                continue
        ok, frame = cap.read()
        if not ok or frame is None:
            cap.release(); cap = None
            continue

        with lock:
            g = GridMask(corners, rotation[0])
        tracker.grid = g

        warped = g.warp(frame)
        latest_frame[0] = frame
        latest_warped[0] = warped
        if n % 5 == 0:
            vision["occ"] = occ_model.state(warped)

        overlay = g.draw_overlay(frame)
        draw_pieces(overlay, g)
        phase = state["phase"]
        status = state["status_text"]
        cv2.putText(overlay, f"{phase}: {status}", (8, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)

        state["jpeg_mask"] = cv2.imencode(".jpg", overlay, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        state["jpeg_raw"]  = cv2.imencode(".jpg", frame,   [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        state["warp"]      = cv2.imencode(".jpg", cv2.resize(warped, (600, 400)),
                                          [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

        if tracker.baseline is not None:
            hm = tracker.diff_heatmap(warped)
            state["heatmap"] = cv2.imencode(".jpg", hm, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()

        n += 1
        if time.time() - t0 >= 2:
            state["fps"] = n / (time.time() - t0)
            n, t0 = 0, time.time()


# ───── Piece tracking ─────
def expected_cells(g):
    """Where the game expects pieces: (occupied, known), 8 x 12 bools each.
    Capture boxes count as known (empty) only while nothing has been captured."""
    board = engine.board if engine else chess.Board()
    occ = np.zeros((ROWS, COLS), bool)
    for sq in board.piece_map():
        col, row = g.square_cell(sq)
        occ[row, col] = True
    known = np.ones((ROWS, COLS), bool)
    if len(board.piece_map()) < 32:
        known[:, BOARD_COLS:] = False
    return occ, known


def calibrate_pieces():
    warp = latest_warped[0]
    if warp is None:
        return False
    occ, known = expected_cells(tracker.grid)
    vision["occ"] = occ_model.calibrate(warp, occ, known)
    print(f"[Vision] Piece tracking calibrated, threshold {occ_model.thr:.1f}")
    return True


def piece_report(g):
    """Live occupancy compared with the game, for /api/state."""
    st = vision["occ"]
    if st is None:
        return {"calibrated": False}
    exp, known = expected_cells(g)
    seen = st["occupied"]
    missing = [g.square_name(c, r) for r in range(ROWS) for c in range(BOARD_COLS) if exp[r, c] and not seen[r, c]]
    extra = [g.square_name(c, r) for r in range(ROWS) for c in range(BOARD_COLS) if seen[r, c] and not exp[r, c]]
    return {
        "calibrated": True,
        "occupied": seen.astype(int).tolist(),
        "expected": [[int(exp[r, c]) if known[r, c] else None for c in range(COLS)] for r in range(ROWS)],
        "names": [[g.square_name(c, r) if c < BOARD_COLS else None for c in range(COLS)] for r in range(ROWS)],
        "seen": int(seen[:, :BOARD_COLS].sum()),
        "want": int(exp[:, :BOARD_COLS].sum()),
        "captured_seen": int(seen[:, BOARD_COLS:].sum()),
        "missing": missing, "extra": extra,
    }


def board_clear_report():
    """Is the mat empty? From the game's own piece detector (OccupancyModel, vision["occ"]), which
    is learned from the known position at each game baseline. {"known": False} before that."""
    st = vision["occ"]
    g = tracker.grid
    if st is None or g is None:
        return {"known": False, "clear": None, "squares": []}
    seen = st["occupied"]
    squares = []
    for r in range(ROWS):
        for c in range(COLS):
            if seen[r, c]:
                squares.append(g.square_name(c, r) if c < BOARD_COLS else f"capture box {c - BOARD_COLS + 1}/{r + 1}")
    return {"known": True, "clear": not squares, "squares": squares}


def draw_pieces(img, g):
    """Marks cells with a piece on the camera overlay; red where the game disagrees."""
    st = vision["occ"]
    if st is None:
        return
    exp, known = expected_cells(g)
    for r in range(ROWS):
        for c in range(COLS):
            seen = st["occupied"][r, c]
            wrong = known[r, c] and seen != exp[r, c]
            if not seen and not wrong:
                continue
            ctr = tuple(int(v) for v in g.cell_to_image_poly(c, r).mean(axis=0))
            if seen:
                cv2.circle(img, ctr, 6, (0, 0, 255) if wrong else (0, 220, 255), -1)
            if wrong:
                cv2.circle(img, ctr, 11, (0, 0, 255), 2)


# ───── Game Loop ─────
def game_loop():
    global engine, arm

    state["status_text"] = "Loading Stockfish engine..."
    state["phase"] = "INIT"
    print("[Game] Initializing engine and arm...")
    engine = ChessGame()
    arm = ArmKinematics(gantry)
    arm.vision_fn = real_vision
    arm.piece_fn = real_pieces
    arm.sim_fn = lambda: twin is not None and twin.mode == "sim"   # the camera's height model is the real robot's
    if twin is not None:
        arm.rotation_fn = twin.rotation

    while True:
        gen = game_gen[0]
        try:
            play_game(gen)
        except Restart:
            print("[Game] New game requested")
            continue
        # Game over: wait for "New game"
        state["phase"] = "GAME_OVER"
        state["status_text"] = engine.get_status_text()
        print(f"[Game] GAME OVER: {state['status_text']}")
        while game_gen[0] == gen:
            time.sleep(0.3)


def play_game(gen):
    engine.board.reset()
    engine.last_eval = None
    state["move_log"] = []
    state["engine_move"] = None
    state["arm_waypoints"] = []
    state["arm_step"] = 0
    state["detected_uci"] = ""
    state["top_candidates"] = []

    # Baseline
    state["phase"] = "BASELINE"
    if camera_enabled[0]:
        state["status_text"] = "Press '📸 Capture Baseline' when pieces are in starting position."
    else:
        state["status_text"] = "No camera: set up the pieces, then press '▶ Start game'."
    print("[Game] Waiting for baseline capture button...")
    wait_while(lambda: state["phase"] == "BASELINE", gen)
    home_for_game(gen)

    # Main game loop
    while not engine.is_game_over():
        if state.get("game_mode") == "pvp" or engine.is_player_turn(chess.WHITE):
            human_turn(gen)
        else:
            engine_turn(gen)


ROBOT_MOVES_PLAYER = getattr(config, "ROBOT_MOVES_PLAYER", True)


def human_turn(gen):
    side = "White" if engine.board.turn == chess.WHITE else "Black"
    state["phase"] = "WAITING_HUMAN"
    state["status_text"] = engine.get_status_text() + (
        " Pick your move on screen - the robot moves the piece." if ROBOT_MOVES_PLAYER else
        " Move a piece, then press '✅ I moved'." if has_camera() else " Make your move, then type it below (e.g. e2e4).")
    state["top_candidates"] = []
    state["detected_uci"] = ""
    human_moved[0] = False
    confirmed_move_uci[0] = None
    print("[Game] Waiting for human move button...")

    # Block until "I moved" is pressed (or a move is typed straight away)
    wait_while(lambda: not human_moved[0] and confirmed_move_uci[0] is None, gen)

    # Analyse the board change
    candidates = []
    if confirmed_move_uci[0] is None and has_camera() and tracker.baseline is not None and not ROBOT_MOVES_PLAYER:
        state["phase"] = "DETECTING"
        state["status_text"] = "Analyzing board changes..."
        time.sleep(1.5)  # let the board fully stabilize
        scores = tracker.compute_diff_scores(latest_warped[0])
        # Score each legal move: mat rows are files, columns are ranks
        g = tracker.grid
        for move in engine.get_legal_moves():
            from_col, from_row = g.square_cell(move.from_square)
            to_col, to_row = g.square_cell(move.to_square)
            candidates.append((scores[from_row, from_col] + scores[to_row, to_col], move))
        candidates.sort(key=lambda x: -x[0])
    top = candidates[:5]
    state["top_candidates"] = [
        {"uci": m.uci(), "san": engine.board.san(m), "score": round(float(s), 1)} for s, m in top
    ]
    if top:
        best_score, best_move = top[0]
        state["detected_uci"] = best_move.uci()
        state["status_text"] = (f"Best guess: {engine.board.san(best_move)} ({best_move.uci()}) "
                                f"score={best_score:.1f}. Confirm or pick another.")
        print(f"[Game] Top candidates: {[(m.uci(), round(float(s), 1)) for s, m in top]}")
    else:
        state["status_text"] = "Type the move you played (e.g. e2e4) and press Confirm."

    # Wait for user to confirm a move (they can pick from top candidates or type UCI)
    state["phase"] = "CONFIRM"
    while True:
        wait_while(lambda: confirmed_move_uci[0] is None, gen)
        chosen_uci = confirmed_move_uci[0].strip().lower()
        confirmed_move_uci[0] = None
        try:
            chosen_move = chess.Move.from_uci(chosen_uci)
        except ValueError:
            state["status_text"] = f"'{chosen_uci}' is not a move like e2e4. Try again."
            continue
        if chosen_move not in engine.board.legal_moves:
            # a pawn reaching the last rank without a piece letter: promote to a queen
            promo = chess.Move(chosen_move.from_square, chosen_move.to_square, chess.QUEEN)
            if chosen_move.promotion is None and promo in engine.board.legal_moves:
                chosen_move = promo
            else:
                state["status_text"] = f"Move {chosen_uci} is illegal! Pick or type another."
                print(f"[Game] Illegal move: {chosen_uci}")
                continue
        break

    san_applied = engine.board.san(chosen_move)
    waypoints = arm.generate_move_trajectory(engine.board, chosen_move) if ROBOT_MOVES_PLAYER else None
    if waypoints:
        # the robot moves the player's piece too: plan before the move is on the board
        state["arm_waypoints"], state["arm_step"], state["arm_side"] = waypoints, 0, side
        state["phase"] = "ARM_MOVING"
    engine.board.push(chosen_move)
    state["move_log"].append({
        "turn": len(state["move_log"]) + 1,
        "uci": chosen_move.uci(), "san": san_applied, "side": side
    })
    print(f"[Game] Human confirmed: {san_applied} ({chosen_move.uci()})")
    if waypoints:
        reply = chain_engine_reply(waypoints, gen)       # player vs robot: the reply in the same run, one park
        if reply:
            waypoints, label = reply
            state["arm_waypoints"], state["arm_step"] = waypoints, 0
        else:
            label = san_applied
        run_arm(waypoints, label, gen)
    # Update baseline
    if has_camera():
        tracker.set_baseline(latest_warped[0])
        calibrate_pieces()


def chain_engine_reply(waypoints, gen):
    """Player vs robot, with the robot moving the player's piece: works out the engine's reply now
    and puts it straight after the player's move, without parking in between (the camera finds the
    pieces of both moves in one picture first). Returns (waypoints, label), or None to play the
    player's move alone. config.CHAIN_ENGINE_REPLY = False turns it off."""
    if (not getattr(config, "CHAIN_ENGINE_REPLY", True) or state.get("game_mode") == "pvp"
            or engine.is_game_over() or engine.is_player_turn(chess.WHITE)):
        return None
    if not waypoints or waypoints[-1].get("desc") != "Return to park position":
        return None
    state["phase"] = "ENGINE_THINKING"
    state["status_text"] = "Stockfish is thinking..."
    best = engine.get_best_engine_move()
    if game_gen[0] != gen:
        raise Restart
    if best is None:
        return None
    side = "White" if engine.board.turn == chess.WHITE else "Black"
    san = engine.board.san(best)
    reply = arm.generate_move_trajectory(engine.board, best)
    ok, san_applied = engine.apply_move(best)
    if not ok:
        return None
    state["engine_move"] = best.uci()
    state["move_log"].append({"turn": len(state["move_log"]) + 1, "uci": best.uci(), "san": san_applied, "side": side})
    player_san = state["move_log"][-2]["san"]
    print(f"[Game] Engine reply {san} ({best.uci()}) played straight after {player_san}, no park in between")
    return waypoints[:-1] + reply, f"{player_san} and {san}"


def engine_turn(gen):
    state["phase"] = "ENGINE_THINKING"
    state["status_text"] = "Stockfish is thinking..."
    print("[Game] Engine thinking...")

    best_move = engine.get_best_engine_move()
    if game_gen[0] != gen:
        raise Restart
    if best_move is None:
        return

    uci = best_move.uci()
    san = engine.board.san(best_move)
    state["engine_move"] = uci
    state["status_text"] = f"Engine plays: {san} ({uci})"
    print(f"[Game] Engine move: {san} ({uci})")

    waypoints = arm.generate_move_trajectory(engine.board, best_move)
    state["arm_waypoints"] = waypoints
    state["arm_step"] = 0
    state["arm_side"] = "Black"
    state["phase"] = "ARM_MOVING"

    ok, san_applied = engine.apply_move(best_move)
    if ok:
        state["move_log"].append({
            "turn": len(state["move_log"]) + 1,
            "uci": uci, "san": san_applied, "side": "Black"
        })

    run_arm(waypoints, san, gen)

    if not has_camera() or ROBOT_MOVES_PLAYER:
        return
    # Wait for re-baseline after engine move
    time.sleep(1)
    state["status_text"] = f"Engine played {san}. Press '📸 Re-Baseline' then your turn!"
    state["phase"] = "WAIT_REBASELINE"
    wait_while(lambda: state["phase"] == "WAIT_REBASELINE", gen)


def home_for_game(gen):
    """Start of every game: homes all axes (counters exact, camera slip cleared), then parks at the
    travel height so the camera sees the board. On a failure, waits for Resume (try again) or Done
    (play on without it). config.HOME_ON_START = False skips it."""
    if not getattr(config, "HOME_ON_START", True):
        return
    while True:
        if calib.running:
            state["phase"] = "ARM_WAITING"
            state["status_text"] = "The robot homes once the gantry calibration finishes."
            wait_while(lambda: calib.running, gen)
        g = arm.gantry
        state["phase"] = "ARM_MOVING"
        state["status_text"] = "Homing the robot before the game..."
        g.busy_reason = "homing before the game"
        print("[Game] Homing before the game")
        try:
            g.home_all()
            arm.cal = load_calibration()
            arm._move(z=arm.travel_z())
            px, py = arm.cal["park"]
            arm._move(x=px, y=py)
            print("[Game] Homed and parked")
            return
        except GantryError as e:
            error = str(e)
            print(f"[Game] Homing failed: {error}")
        finally:
            g.busy_reason = None
        state["phase"] = "ARM_ERROR"
        state["status_text"] = (f"Homing failed: {error}. Fix it (Unlock / check the switches), then Resume "
                                f"to home again - or press Done to play without homing.")
        arm_choice[0] = None
        wait_while(lambda: arm_choice[0] is None, gen)
        if arm_choice[0] == "skip":
            return


def run_arm(waypoints, san, gen):
    """Plays the waypoints on the gantry. On a failure, waits for Resume or Done-by-hand."""
    start = 0
    while True:
        if calib.running:
            # never share the gantry with the calibration: hold the move until it is over
            state["phase"] = "ARM_WAITING"
            state["status_text"] = f"Robot will play {san} once the gantry calibration finishes."
            print(f"[Game] {san} waits for the gantry calibration")
            wait_while(lambda: calib.running, gen)
        state["phase"] = "ARM_MOVING"
        state["status_text"] = f"Robot playing {san}..."
        gantry.busy_reason = f"the robot is playing {san}"
        try:
            def on_step(i, pt):
                state["arm_step"] = start + i
                state["status_text"] = f"Robot playing {san}: {pt['desc']}"
            arm.execute_waypoints(waypoints[start:], on_step=on_step)
            state["arm_step"] = len(waypoints)
            return
        except GantryError as e:
            error = str(e)
            print(f"[Game] Arm error: {error}")
            start = state["arm_step"]
        finally:
            gantry.busy_reason = None

        state["phase"] = "ARM_ERROR"
        state["status_text"] = (f"Robot stopped during {san}: {error}. Fix it (Unlock / Home all), "
                                f"then Resume - or finish the move by hand and press Done.")
        arm_choice[0] = None
        wait_while(lambda: arm_choice[0] is None, gen)
        if arm_choice[0] == "skip":
            return


# ───── HTTP server ─────
SAFE_WHILE_BUSY = {"stop", "!", "estop", "?", "status", "cfg", "help"}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)

        if u.path in ("/", "/index.html", "/play"):
            self._file(os.path.join(WEBAPP, "index.html"), "text/html; charset=utf-8")

        elif u.path in ("/admin", "/admin/"):
            self._file(os.path.join(WEBAPP, "admin.html"), "text/html; charset=utf-8")

        elif u.path.startswith("/static/"):
            name = u.path[len("/static/"):]
            ext = os.path.splitext(name)[1]
            if "/" in name or name.startswith(".") or ext not in STATIC_TYPES:
                self._send(404, "text/plain", b"not found")
            else:
                self._file(os.path.join(WEBAPP, "static", name), STATIC_TYPES[ext])

        elif u.path == "/api/pieces":
            d = piece_locator.status()
            d["log"] = arm.piece_log if arm is not None else []
            d["active"] = real_pieces() is not None and bool(getattr(config, "PIECE_LOCATE", False))
            self._send(200, "application/json", json.dumps(d).encode())

        elif u.path == "/api/pieces/locate":
            sq = (q.get("square") or [""])[0].strip().lower()
            try:
                import chess as _chess
                s_ = _chess.parse_square(sq)
                a = arm if arm is not None else twin.arm
                piece = (q.get("piece") or [""])[0].strip()[:1] or None
                if piece is None:
                    pc = engine.board.piece_at(s_) if engine is not None else None
                    piece = pc.symbol() if pc else None
                if (q.get("park") or ["0"])[0] == "1":       # go where the empty picture was taken first
                    if busy_why():
                        self._send(409, "text/plain", f"busy - {busy_why()}".encode())
                        return
                    gantry.busy_reason = "parking for the piece finder"
                    try:
                        a.cal = load_calibration()
                        a.park_for_camera()                   # X+ park
                    finally:
                        gantry.busy_reason = None
                r = piece_locator.locate(a.square_to_mat_mm(sq), piece,
                                         frame=None if (q.get("force") or ["0"])[0] != "1" else latest_frame[0], debug=True)
                r["square"], r["piece"] = sq, piece
                if r.get("found") and r.get("shift_mm"):     # the offset in board terms: toward the h-file, toward rank 8
                    p0, pf, pr = (np.float64(a.square_to_mat_mm(n)) for n in ("a1", "b1", "a2"))
                    fv, rv = (pf - p0) / np.linalg.norm(pf - p0), (pr - p0) / np.linalg.norm(pr - p0)
                    sh = np.float64(r["shift_mm"])
                    r["board_mm"] = [round(float(sh @ fv), 2), round(float(sh @ rv), 2)]
                self._send(200, "application/json", json.dumps(r).encode())
            except GantryError as e:
                self._send(409, "text/plain", f"could not park for the camera: {e}".encode())
            except ValueError:
                self._send(400, "text/plain", f"not a square: {sq!r}".encode())

        elif u.path == "/api/pieces/selftest":
            self._send(200, "application/json", json.dumps({"status": selftest.status, "summary": selftest.summary(),
                                                            "results": selftest.results[-20:]}).encode())

        elif u.path == "/api/pieces/clear":
            self._send(200, "application/json", json.dumps(board_clear_report()).encode())

        elif u.path == "/api/pieces/debug.jpg":
            import piece_locator as _pl
            try:
                with open(_pl.DEBUG_FILE, "rb") as fh:
                    self._send(200, "image/jpeg", fh.read())
            except OSError:
                self._send(404, "text/plain", b"no picture yet")

        elif u.path == "/api/state":
            board = engine.board if engine else chess.Board()
            last = board.move_stack[-1].uci() if board.move_stack else None
            king = board.king(board.turn) if board.is_check() else None
            your_turn = state["phase"] in ("WAITING_HUMAN", "CONFIRM")
            body = json.dumps({
                "phase": state["phase"],
                "status": state["status_text"],
                "fps": round(state["fps"], 1),
                "camera": state["camera"],
                "has_camera": has_camera(),
                "fen": board.fen(),
                "turn": "White" if board.turn == chess.WHITE else "Black",
                "last_move": last,
                "moves": state["move_log"],
                "legal": [m.uci() for m in board.legal_moves] if your_turn else [],
                "check": chess.square_name(king) if king is not None else None,
                "eval": engine.last_eval if engine else None,
                "result": board.result() if board.is_game_over() else None,
                "outcome": engine.get_status_text() if engine and board.is_game_over() else None,
                "detected": state["detected_uci"],
                "engine_move": state["engine_move"],
                "engine": "stockfish" if engine and engine.engine else "built-in (Stockfish not found)",
                "candidates": state["top_candidates"],
                "waypoints": state["arm_waypoints"],
                "arm_step": state["arm_step"],
                "arm_side": state.get("arm_side"),
                "robot_moves_player": ROBOT_MOVES_PLAYER,
                "game_mode": state.get("game_mode", "pvc"),
                "gantry": dict(gantry.info(), busy=busy_why()),
                "calibrating": calib.running,
                "mode": twin.mode if twin else None,
                "vision": {
                    "rotation": rotation[0], "a1": A1_CORNER[rotation[0]],
                    "detect": vision["detect"],
                    "pieces": piece_report(tracker.grid) if has_camera() else {"calibrated": False},
                },
            })
            self._send(200, "application/json", body.encode())

        elif calib.running and u.path in ("/api/capture_baseline", "/api/human_moved", "/api/confirm_move",
                                          "/api/new_game", "/api/arm_resume", "/api/arm_skip"):
            # the gantry calibration owns the robot and the board: no game moves until it is done
            self._send(409, "text/plain", b"busy - the gantry calibration is running; moves wait until it finishes")

        elif u.path == "/api/capture_baseline":
            m = q.get("mode", [None])[0]
            if m in ("pvp", "pvc") and state["phase"] == "BASELINE":
                state["game_mode"] = m
                print(f"[API] Game mode: {'player vs player' if m == 'pvp' else 'player vs robot'}")
            warp = latest_warped[0]
            if warp is not None and camera_enabled[0]:
                tracker.set_baseline(warp)
                calibrate_pieces()
                print("[API] Baseline captured!")
                state["status_text"] = "Baseline captured!"
            if state["phase"] in ("BASELINE", "WAIT_REBASELINE"):
                state["phase"] = "WAITING_HUMAN"
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/human_moved":
            print("[API] Human says: I moved!")
            human_moved[0] = True
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/confirm_move":
            uci = q.get("uci", [None])[0]
            if uci:
                confirmed_move_uci[0] = uci
                print(f"[API] Move confirmed: {uci}")
            self._send(200, "text/plain", b"ok")

        elif u.path in ("/api/arm_resume", "/api/arm_skip"):
            arm_choice[0] = "resume" if u.path.endswith("resume") else "skip"
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/new_game":
            print("[API] New game")
            m = q.get("mode", [None])[0]
            if m in ("pvp", "pvc"):
                state["game_mode"] = m
            game_gen[0] += 1
            if state["phase"] != "ARM_MOVING":      # a robot move in progress finishes first
                state["phase"] = "INIT"
                state["status_text"] = "Starting a new game..."
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/calibration":
            self._send(200, "application/json", json.dumps(load_calibration()).encode())

        elif u.path == "/api/serial/events":
            self._serial_events()

        elif u.path == "/api/pose/events":
            self._pose_events()

        elif u.path == "/api/twin/info":
            self._send(200, "application/json", json.dumps(twin.info()).encode())

        elif u.path.startswith("/twin/"):
            name = u.path[len("/twin/"):]
            types = {".json": "application/json", ".bin": "application/octet-stream", ".png": "image/png"}
            ext = os.path.splitext(name)[1]
            path = os.path.join(WEB_DIR, name)
            if "/" in name or ext not in types or not os.path.isfile(path):
                self._send(404, "text/plain", b"not found")
                return
            with open(path, "rb") as f:
                self._send(200, types[ext], f.read())

        elif u.path == "/api/detect_board":
            frame = latest_frame[0]
            if frame is None:
                self._send(409, "application/json", json.dumps({"ok": False, "message": "No camera picture yet."}).encode())
                return
            res = find_board(frame)
            out = {k: v for k, v in res.items() if k not in ("corners", "board")}
            if res["ok"]:
                with lock:
                    valid = rotations_for(res["dark_corners"])
                    if rotation[0] not in valid:
                        rotation[0] = valid[0]
                    corners[:] = res["corners"]
                    keep_corners()
                out["corners"] = np.round(res["corners"], 1).tolist()
                out["a1"] = A1_CORNER[rotation[0]]
                occ_model.thr = None            # squares moved: piece tracking must be re-learned
                vision["occ"] = None
            vision["detect"] = out
            print(f"[Vision] {res['message']}")
            self._send(200, "application/json", json.dumps(out).encode())

        elif u.path == "/api/gantry_cal":
            since = int(q.get("since", ["0"])[0] or 0)
            self._send(200, "application/json", json.dumps(calib.status(since), default=float).encode())

        elif u.path == "/api/vision/calibrate":
            since = int(q.get("since", ["0"])[0] or 0)
            self._send(200, "application/json", json.dumps(cam_cal().status(since), default=float).encode())

        elif u.path == "/api/vision":
            d = gripper_vision.status()
            st = gantry.status if gantry is not None else None
            if st:
                d["z"] = st["pos"][2]
                d["trusted_here"] = gripper_vision.trusted_at(st["pos"][2])
                if d["model"].get("h0") is not None:
                    d["tcp_h_here"] = round(d["model"]["h0"] - d["model"]["mm_per_step"] * st["pos"][2], 1)
            d["active"] = real_vision() is not None and bool(getattr(config, "VISION_CORRECT", False))
            d["log"] = sorted((arm.vision_log if arm is not None else []) + twin.arm.vision_log, key=lambda e: e.get("t", 0))[-20:]
            d["slip_steps"] = twin.arm._drift_now()
            d["tcp_taught"] = twin.arm._tcp_taught()
            bp = gripper_vision.cfg.get("board_pose") or {}
            d["board_pose_t"] = bp.get("t")
            d["log"] = sorted(d["log"], key=lambda e: e["t"])[-20:]
            self._send(200, "application/json", json.dumps(d, default=float).encode())

        elif u.path == "/api/aruco":
            frame = latest_frame[0]
            if frame is None:
                self._send(409, "application/json", json.dumps({"ok": False, "message": "No camera picture yet."}).encode())
                return
            try:
                res = aruco_detect(frame, aruco_calib_file())
                res["ok"] = True
            except Exception as e:
                res = {"ok": False, "message": f"{type(e).__name__}: {e}"}
            self._send(200, "application/json", json.dumps(res, default=float).encode())

        elif u.path == "/aruco.mjpg":
            # the camera picture with every ArUco marker outlined and labelled (~3 fps, it is work)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                last = None
                while True:
                    frame = latest_frame[0]
                    if frame is not None and frame is not last:
                        last = frame
                        img = aruco_draw(frame, aruco_detect(frame, aruco_calib_file()))
                        k = min(1.0, 1280 / img.shape[1])
                        if k < 1:
                            img = cv2.resize(img, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
                        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
                        if ok:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg.tobytes() + b"\r\n")
                    time.sleep(0.3)
            except Exception:
                pass

        elif u.path == "/api/flip_board":
            with lock:
                rotation[0] = (rotation[0] + 2) % 4      # a1 to the opposite dark corner
                keep_corners()
            occ_model.thr = None
            vision["occ"] = None
            self._send(200, "application/json", json.dumps({"a1": A1_CORNER[rotation[0]]}).encode())

        elif u.path == "/api/calibrate_pieces":
            ok = has_camera() and calibrate_pieces()
            self._send(200 if ok else 409, "text/plain", b"ok" if ok else b"no camera picture")

        elif u.path == "/move":
            i, dx, dy = int(q["i"][0]), float(q["dx"][0]), float(q["dy"][0])
            with lock:
                corners[i] = corners[i] + np.array([dx, dy], dtype=np.float32)
                keep_corners()
            self._send(200, "text/plain", b"ok")

        elif u.path in ("/mask.mjpg", "/raw.mjpg", "/warp.mjpg", "/heatmap.mjpg"):
            key = {
                "/mask.mjpg": "jpeg_mask", "/raw.mjpg": "jpeg_raw",
                "/warp.mjpg": "warp", "/heatmap.mjpg": "heatmap",
            }[u.path]
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while True:
                    jpg = state.get(key)
                    if jpg is not None:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(0.07)
            except Exception:
                pass

        else:
            self._send(404, "text/plain", b"not found")

    def do_POST(self):
        u = urlparse(self.path)
        body = self.rfile.read(int(self.headers.get("Content-Length") or 0)).decode(errors="replace")

        if u.path in ("/api/pieces/selftest/start", "/api/pieces/selftest/stop", "/api/pieces/selftest/clear"):
            try:
                if u.path.endswith("start"):
                    if real_pieces() is None:
                        raise RuntimeError("the self-test needs the real robot with the live camera")
                    if state.get("phase") in ("ARM_MOVING", "ARM_WAITING", "ARM_ERROR", "ENGINE_THINKING"):
                        raise RuntimeError("a game move is in progress - wait for it to finish")
                    d = json.loads(body or "{}")
                    sq = str(d.get("square", "")).strip().lower()
                    chess.parse_square(sq)
                    pc = str(d.get("piece") or "p")[:1]
                    selftest.start(sq, pc, trials=max(1, min(60, int(d.get("trials") or 9))))
                elif u.path.endswith("stop"):
                    selftest.stop()
                else:
                    selftest.clear()
                self._send(200, "application/json", json.dumps({"ok": True, **selftest.status}).encode())
            except (RuntimeError, ValueError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/pieces/learn_empty":
            try:
                if busy_why():
                    raise RuntimeError(f"busy - {busy_why()}")
                force = bool(json.loads(body or "{}").get("force"))
                a = arm if arm is not None else twin.arm
                gantry.busy_reason = "parking for the empty-mat picture"
                try:
                    a.cal = load_calibration()
                    a.park_for_camera(settle=1.0)             # the picture is always taken at the X+ park
                finally:
                    gantry.busy_reason = None
                time.sleep(1.0)                               # the piece detector looks again (every 5 frames)
                rep = board_clear_report()
                if rep["known"] and not rep["clear"] and not force:
                    self._send(409, "application/json", json.dumps({
                        "ok": False, "pieces": rep["squares"],
                        "message": "pieces still on the mat: " + ", ".join(rep["squares"])}).encode())
                    return
                r = piece_locator.learn_empty()
                self._send(200, "application/json", json.dumps(r).encode())
            except GantryError as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": f"could not park: {e}"}).encode())
            except RuntimeError as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/serial/send":
            # Raw text for the firmware, newline-terminated; "!" alone is the e-stop.
            if busy_why():
                words = {ln.split()[0].lower() for ln in body.replace("!", "\n!\n").splitlines() if ln.strip()}
                if not words <= SAFE_WHILE_BUSY:
                    self._send(409, "text/plain", f"busy - {busy_why()}".encode())
                    return
            gantry.send(body)
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/mode":
            try:
                mode = json.loads(body or "{}").get("mode")
                twin.set_mode(mode)
                self._send(200, "application/json", json.dumps({"ok": True, "mode": twin.mode}).encode())
            except GantryError as e:
                self._send(409, "application/json", json.dumps({"ok": False, "mode": twin.mode, "message": str(e)}).encode())
            except ValueError as e:
                self._send(400, "text/plain", str(e).encode())

        elif u.path == "/api/gantry_cal/start":
            try:
                opts = json.loads(body or "{}")
                if gantry.busy_reason:
                    raise RuntimeError(f"busy - {gantry.busy_reason}")
                if not has_camera():
                    raise RuntimeError("no camera picture: the calibration measures the gripper markers with the camera")
                fr = latest_frame[0]
                if fr is not None and not (twin is not None and twin.mode == "sim"):
                    cw, ch = camera_size()
                    fh, fw = fr.shape[:2]
                    if abs(fw / fh - cw / ch) > 0.01 or fw > cw:
                        raise RuntimeError(f"the camera gives {fw} x {fh} pictures but its lens calibration "
                                           f"(camera_calib.npz) is for {cw} x {ch}: every measurement would be wrong. "
                                           "Restart the game server so it opens the camera at the calibrated size.")
                calib.start(opts, gantry, lambda: latest_frame[0], twin, f"http://127.0.0.1:{server_port[0]}")
                self._send(200, "application/json", json.dumps({"ok": True}).encode())
            except (RuntimeError, ValueError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/gantry_cal/stop":
            calib.stop(gantry)
            self._send(200, "application/json", b'{"ok": true}')

        elif u.path == "/api/gantry_cal/key":
            ok = calib.key(str(json.loads(body or "{}").get("key", "")))
            self._send(200 if ok else 409, "application/json", json.dumps({"ok": ok}).encode())

        elif u.path == "/api/gantry_cal/answer":
            calib.answer(bool(json.loads(body or "{}").get("yes")))
            self._send(200, "application/json", b'{"ok": true}')

        elif u.path == "/api/vision/calibrate":
            # closed-loop calibration with the camera: {"squares": "all" | "grid" | [..],
            # "lift": false, "table": true, "tol_mm": 0.3}. The board must be clear.
            try:
                if real_vision() is None:
                    raise RuntimeError("the camera calibration needs the real robot and the live camera")
                if calib.running:
                    raise RuntimeError("the gantry calibration is running")
                cam_cal().start(json.loads(body or "{}"))
                self._send(200, "application/json", json.dumps({"ok": True}).encode())
            except (RuntimeError, ValueError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/vision/calibrate/stop":
            cam_cal().stop()
            self._send(200, "application/json", b'{"ok": true}')

        elif u.path == "/api/vision/center":
            # closed loop, right now: centre the jaws over a square (default: the one under them)
            # at whatever height they are at
            try:
                if real_vision() is None:
                    raise RuntimeError("the camera check needs the real robot and the live camera")
                if busy_why():
                    raise RuntimeError(f"busy - {busy_why()}")
                st = gantry.status
                if st is None or st["state"] != "IDLE":
                    raise RuntimeError("the robot is not idle")
                if st["homed"] != 7:
                    raise RuntimeError("the robot is not homed")
                a = twin.arm
                x, y, z = st["pos"]
                sq = str(json.loads(body or "{}").get("square", "")).strip().lower()
                if sq:
                    tx, ty = a.square_to_mat_mm(sq)
                else:
                    col, row = a.steps_to_cell(x, y)
                    col, row = int(round(col)), int(round(row))
                    tx, ty = (col + 0.5) * 50.0, (row + 0.5) * 50.0
                n0 = len(a.vision_log)
                gantry.busy_reason = "centring the jaws with the camera"
                try:
                    nx, ny = a.vision_fix(x, y, (tx, ty), z, "centre " + (sq or "here"))
                finally:
                    gantry.busy_reason = None
                log = a.vision_log[n0:] if len(a.vision_log) > n0 else a.vision_log[-1:]
                self._send(200, "application/json", json.dumps(
                    {"ok": True, "target": [tx, ty], "steps": [nx, ny], "log": log}, default=float).encode())
            except (RuntimeError, ValueError, GantryError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/vision/board_pose":
            # measure the mat's pose again from the grid in the live picture (after the camera was
            # knocked; the camera loop also does it by itself when the corner markers are off)
            try:
                if real_vision() is None:
                    raise RuntimeError("needs the real robot and the live camera")
                r = gripper_vision.refresh_pose(why="asked from the dashboard")
                self._send(200, "application/json", json.dumps(r, default=float).encode())
            except RuntimeError as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path in ("/api/vision/fit", "/api/vision/forget", "/api/vision/ids"):
            # fit: refit the gripper model from the logged pictures. forget: stop using the pictures
            # logged so far (new gripper / moved marker). ids {"extender": 5}: set a plate's ID
            try:
                req = json.loads(body or "{}")
                if u.path.endswith("/fit"):
                    r = gripper_vision.fit()
                elif u.path.endswith("/forget"):
                    gripper_vision.forget()
                    r = {"ok": True}
                else:
                    import gripper_tracker as _gt
                    t = _gt.load_track()
                    ids = dict(t.get("ids") or {})
                    for k, v in req.items():
                        ids[str(k)] = None if v in (None, "") else int(v)
                    t["ids"] = ids
                    _gt._save(_gt.TRACK_FILE, t)
                    r = {"ok": True, "ids": ids}
                self._send(200, "application/json", json.dumps(r, default=float).encode())
            except (RuntimeError, ValueError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path in ("/api/vision/measure", "/api/vision/teach", "/api/vision/touch"):
            # measure: where the camera sees the jaws now. teach {"square": "a1"}: the jaws are
            # centred over that square by hand, at the Z the checks run at (the travel height).
            try:
                if real_vision() is None:
                    raise RuntimeError("the camera check needs the real robot and the live camera")
                st = gantry.status
                if st is None:
                    raise RuntimeError("no status from the robot yet")
                if st["state"] != "IDLE":
                    raise RuntimeError(f"the robot is {st['state']}: wait until it stops")
                z = st["pos"][2]
                if u.path.endswith("/touch"):
                    # the jaw tips are lowered by hand until they just touch the mat
                    # (or, when they cannot reach it, the gap measured with a ruler: {"height_mm": 12.5})
                    r = gripper_vision.teach_touch(z, float(json.loads(body or "{}").get("height_mm") or 0.0))
                    r["ok"] = True
                elif u.path.endswith("/measure"):
                    r = gripper_vision.measure(z, n=5)
                    req = json.loads(body or "{}")
                    if req.get("square") and "mat" in r:
                        t = arm.square_to_mat_mm(req["square"]) if arm else twin.arm.square_to_mat_mm(req["square"])
                        r["target"] = [round(v, 1) for v in t]
                        r["err_mm"] = [round(t[0] - r["mat"][0], 2), round(t[1] - r["mat"][1], 2)]
                else:
                    sq = str(json.loads(body or "{}").get("square", "")).strip().lower()
                    a = arm or twin.arm
                    if not sq:                      # the square the jaws are over now (nearest centre)
                        from board_vision import cell_to_square
                        jx, jy = a._jaw_steps()
                        col, row = a.steps_to_cell(st["pos"][0] - jx, st["pos"][1] - jy)
                        col, row = int(round(col)), int(round(row))
                        if not (0 <= col < 8 and 0 <= row < 8):
                            raise ValueError("the jaws are not over the board: go to a square first")
                        f_, r_ = cell_to_square(col, row, a.rotation())
                        sq = chess.square_name(chess.square(f_, r_))
                    chess.parse_square(sq)
                    t = a.square_to_mat_mm(sq)
                    r = gripper_vision.teach(sq, t, z)
                    r["ok"] = True
                self._send(200, "application/json", json.dumps(r, default=float).encode())
            except (RuntimeError, ValueError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/goto":
            if calib.running:
                self._send(409, "application/json", json.dumps({"ok": False, "message": "the gantry calibration is running"}).encode())
                return
            try:
                req = json.loads(body or "{}")
                nav = twin.goto(req.get("cell", ""), lower=bool(req.get("lower")))
                self._send(200, "application/json", json.dumps({"ok": True, "nav": nav}).encode())
            except (GantryError, ValueError) as e:
                self._send(409, "application/json", json.dumps({"ok": False, "message": str(e)}).encode())

        elif u.path == "/api/calibration" and twin.mode == "sim":
            # the simulator keeps its own calibration (on the simulated Uno): never the real files
            try:
                new = {k: v for k, v in json.loads(body).items() if k in load_calibration()}
                cal = load_calibration()
                cal.update(new)
                from arm_kinematics import cal_to_uno
                gantry.write_cal(cal_to_uno(cal))
            except (ValueError, GantryError) as e:
                self._send(400, "text/plain", str(e).encode())
                return
            self._send(200, "application/json", json.dumps(load_calibration()).encode())

        elif u.path == "/api/calibration":
            if gantry.busy_reason:
                self._send(409, "text/plain", f"busy - {gantry.busy_reason}".encode())
                return
            try:
                new = json.loads(body)
                try:
                    cal = save_calibration(new, gantry)     # json file + the Uno's EEPROM
                    where = "file and Uno"
                except GantryError as e:
                    cal = save_calibration(new)             # old firmware / no board: file only
                    where = f"file only ({e})"
            except ValueError as e:
                self._send(400, "text/plain", str(e).encode())
                return
            print(f"[API] Calibration saved to {where}: {cal}")
            self._send(200, "application/json", json.dumps(cal).encode())

        else:
            self._send(404, "text/plain", b"not found")

    def _serial_events(self):
        """Every serial line from the board, as Server-Sent Events."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        q = gantry.subscribe()
        try:
            for line in list(gantry.replay.values()):
                self.wfile.write(f"data: {line}\n\n".encode())
            self.wfile.flush()
            while True:
                try:
                    line = q.get(timeout=15)
                    self.wfile.write(f"data: {line}\n\n".encode())
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                self.wfile.flush()
        except Exception:
            pass
        finally:
            gantry.unsubscribe(q)

    def _pose_events(self):
        """The 3D twin's pose (twin.pose()) about 20 times a second, as Server-Sent Events."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        n = -1
        try:
            while True:
                p, n = twin.wait_pose(n)
                self.wfile.write(("data: " + json.dumps(p) + "\n\n").encode())
                self.wfile.flush()
        except Exception:
            pass

    def _file(self, path, ctype):
        try:
            with open(path, "rb") as f:
                body = f.read()
            if ctype.startswith("text/html"):
                body = credit.stamp(body)
            self._send(200, ctype, body)
        except OSError:
            self._send(404, "text/plain", b"not found")

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)


class ThreadedServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Chess robot game server + dashboard")
    ap.add_argument("--port", type=int, default=PORT, help="web port (default 8080)")
    ap.add_argument("--serial", help="Arduino serial port (default: auto-detect)")
    ap.add_argument("--sim", action="store_true", help="start in the 3D simulator (switch on the dashboard)")
    ap.add_argument("--camera", type=int, help="camera index (default: first that works)")
    ap.add_argument("--no-camera", action="store_true", help="no camera: type the moves you play")
    ap.add_argument("--camera-file", help="replay a picture or video instead of a camera (testing)")
    args = ap.parse_args()

    print("=" * 50)
    print("  CHESS ROBOT - Game Server v3 (gantry)")
    print("=" * 50)
    credit.check()
    server_port[0] = args.port
    twin = Twin(serial_port=args.serial, start="sim" if args.sim else "auto")
    gantry = twin.link                      # the real Uno or the simulated one, swapped by twin.set_mode
    twin.on_mode.append(on_mode)
    twin.arm.vision_fn = real_vision
    twin.arm.piece_fn = real_pieces
    if twin.mode == "sim":
        on_mode("sim")
    follow_uno_calibration(gantry)          # the Uno's stored calibration overrides the json
    camera_index[0] = args.camera
    camera_file[0] = args.camera_file
    if args.no_camera:
        camera_enabled[0] = False
        state["camera"] = "disabled (--no-camera)"
    else:
        threading.Thread(target=capture_loop, daemon=True).start()
    threading.Thread(target=game_loop, daemon=True).start()
    print(f"Play:      http://localhost:{args.port}", flush=True)
    print(f"Admin:     http://localhost:{args.port}/admin", flush=True)
    ThreadedServer(("0.0.0.0", args.port), Handler).serve_forever()
