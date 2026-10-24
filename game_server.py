"""
Chess Game Server v3 - Button-Confirm Mode + Gantry Dashboard
================================================================
Human presses "I moved" on the dashboard after making their move on the board.
This eliminates false detections from camera noise/wobble.
Stockfish answers, and the 3-axis gantry (firmware/chess_robot) plays its move.

The server owns the Arduino's serial port. The dashboard (dashboard/index.html,
served at /) controls, tests and calibrates the robot through this server, and
runs the game panel.

Run on Raspberry Pi (or any computer):
    python3 game_server.py                 # auto-detects the Arduino and camera
    python3 game_server.py --sim           # built-in robot simulator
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
import time
from http.server import BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from http.server import HTTPServer
from urllib.parse import urlparse, parse_qs

import cv2
import numpy as np
import chess

from grid_mask import GridMask, save_corners, load_corners
from piece_tracker import PieceTracker
from chess_engine import ChessGame
from arm_kinematics import ArmKinematics, load_calibration, save_calibration
from gantry import GantryLink, GantryError

PORT = 8080
HERE = os.path.dirname(os.path.abspath(__file__))
DASHBOARD = os.path.join(HERE, "dashboard", "index.html")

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
lock = threading.Lock()

grid = GridMask(corners)
tracker = PieceTracker(grid)
engine = None
arm = None
gantry = None
latest_warped = [None]
camera_enabled = [True]
camera_index = [None]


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
def open_camera():
    backend = cv2.CAP_V4L2 if sys.platform.startswith("linux") else cv2.CAP_ANY
    for idx in ([camera_index[0]] if camera_index[0] is not None else [0, 1, 2, 3, 4]):
        cap = cv2.VideoCapture(idx, backend)
        if cap.isOpened():
            ok, _ = cap.read()
            if ok:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                state["camera"] = f"camera {idx}"
                return cap
        cap.release()
    return None


def capture_loop():
    cap = None
    n, t0 = 0, time.time()
    while True:
        if cap is None:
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
            g = GridMask(corners)

        warped = g.warp(frame)
        latest_warped[0] = warped

        overlay = g.draw_overlay(frame)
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


# ───── Game Loop ─────
def game_loop():
    global engine, arm

    state["status_text"] = "Loading Stockfish engine..."
    state["phase"] = "INIT"
    print("[Game] Initializing engine and arm...")
    engine = ChessGame()
    arm = ArmKinematics(gantry)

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

    # Main game loop
    while not engine.is_game_over():
        if engine.is_player_turn(chess.WHITE):
            human_turn(gen)
        else:
            engine_turn(gen)


def human_turn(gen):
    state["phase"] = "WAITING_HUMAN"
    state["status_text"] = engine.get_status_text() + (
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
    if confirmed_move_uci[0] is None and has_camera() and tracker.baseline is not None:
        state["phase"] = "DETECTING"
        state["status_text"] = "Analyzing board changes..."
        time.sleep(1.5)  # let the board fully stabilize
        scores = tracker.compute_diff_scores(latest_warped[0])
        # Score each legal move: mat rows are files, columns are ranks
        for move in engine.get_legal_moves():
            from_col, from_row = chess.square_rank(move.from_square), chess.square_file(move.from_square)
            to_col, to_row = chess.square_rank(move.to_square), chess.square_file(move.to_square)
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
    engine.board.push(chosen_move)
    state["move_log"].append({
        "turn": len(state["move_log"]) + 1,
        "uci": chosen_move.uci(), "san": san_applied, "side": "White"
    })
    print(f"[Game] Human confirmed: {san_applied} ({chosen_move.uci()})")
    # Update baseline
    if has_camera():
        tracker.set_baseline(latest_warped[0])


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

    ok, san_applied = engine.apply_move(best_move)
    if ok:
        state["move_log"].append({
            "turn": len(state["move_log"]) + 1,
            "uci": uci, "san": san_applied, "side": "Black"
        })

    run_arm(waypoints, san, gen)

    if not has_camera():
        return
    # Wait for re-baseline after engine move
    time.sleep(1)
    state["status_text"] = f"Engine played {san}. Press '📸 Re-Baseline' then your turn!"
    state["phase"] = "WAIT_REBASELINE"
    wait_while(lambda: state["phase"] == "WAIT_REBASELINE", gen)


def run_arm(waypoints, san, gen):
    """Plays the waypoints on the gantry. On a failure, waits for Resume or Done-by-hand."""
    start = 0
    while True:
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

        if u.path in ("/", "/index.html"):
            with open(DASHBOARD, "rb") as f:
                self._send(200, "text/html; charset=utf-8", f.read())

        elif u.path == "/api/state":
            board = engine.board if engine else chess.Board()
            last = board.move_stack[-1].uci() if board.move_stack else None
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
                "detected": state["detected_uci"],
                "engine_move": state["engine_move"],
                "engine": "stockfish" if engine and engine.engine else "fallback (first legal move)",
                "candidates": state["top_candidates"],
                "waypoints": state["arm_waypoints"],
                "arm_step": state["arm_step"],
                "gantry": gantry.info(),
            })
            self._send(200, "application/json", body.encode())

        elif u.path == "/api/capture_baseline":
            warp = latest_warped[0]
            if warp is not None and camera_enabled[0]:
                tracker.set_baseline(warp)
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
            game_gen[0] += 1
            if state["phase"] != "ARM_MOVING":      # a robot move in progress finishes first
                state["phase"] = "INIT"
                state["status_text"] = "Starting a new game..."
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/calibration":
            self._send(200, "application/json", json.dumps(load_calibration()).encode())

        elif u.path == "/api/serial/events":
            self._serial_events()

        elif u.path == "/move":
            i, dx, dy = int(q["i"][0]), float(q["dx"][0]), float(q["dy"][0])
            with lock:
                corners[i] = corners[i] + np.array([dx, dy], dtype=np.float32)
                save_corners(corners)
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

        if u.path == "/api/serial/send":
            # Raw text for the firmware, newline-terminated; "!" alone is the e-stop.
            if gantry.busy_reason:
                words = {ln.split()[0].lower() for ln in body.replace("!", "\n!\n").splitlines() if ln.strip()}
                if not words <= SAFE_WHILE_BUSY:
                    self._send(409, "text/plain", f"busy - {gantry.busy_reason}".encode())
                    return
            gantry.send(body)
            self._send(200, "text/plain", b"ok")

        elif u.path == "/api/calibration":
            try:
                cal = save_calibration(json.loads(body))
            except ValueError as e:
                self._send(400, "text/plain", str(e).encode())
                return
            print(f"[API] Calibration saved: {cal}")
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
    ap.add_argument("--sim", action="store_true", help="use the built-in robot simulator")
    ap.add_argument("--camera", type=int, help="camera index (default: first that works)")
    ap.add_argument("--no-camera", action="store_true", help="no camera: type the moves you play")
    args = ap.parse_args()

    print("=" * 50)
    print("  CHESS ROBOT - Game Server v3 (gantry)")
    print("=" * 50)
    gantry = GantryLink(port=args.serial, simulate=args.sim)
    camera_index[0] = args.camera
    if args.no_camera:
        camera_enabled[0] = False
        state["camera"] = "disabled (--no-camera)"
    else:
        threading.Thread(target=capture_loop, daemon=True).start()
    threading.Thread(target=game_loop, daemon=True).start()
    print(f"Dashboard: http://localhost:{args.port}", flush=True)
    ThreadedServer(("0.0.0.0", args.port), Handler).serve_forever()
