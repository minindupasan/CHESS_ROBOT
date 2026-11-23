"""
Test Script: Verifies Arm Decision and Gantry Kinematics (no hardware needed)
Demonstrates how moves like 'e7e5' or captures are mapped into machine (X, Y, Z)
waypoints in motor steps, using the board calibration in gantry_calibration.json.
"""

import chess
import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

from chess_engine import ChessGame
from arm_kinematics import ArmKinematics
from gantry import GantryLink


def print_waypoints(waypoints):
    for i, wp in enumerate(waypoints):
        print(f"  Step {i+1:02d}: X={wp['x']:6d} | Y={wp['y']:6d} | Z={wp['z']:6d} | Gripper={wp['gripper']:7s} | {wp['desc']}")


def test_pipeline():
    print("==================================================")
    print(" AUTONOMOUS CHESS ROBOT: DECISION & ARM TEST")
    print("==================================================")

    game = ChessGame()
    arm = ArmKinematics(GantryLink(simulate=True))

    # 1. Player plays e2 -> e4
    player_move = chess.Move.from_uci("e2e4")
    print(f"\n[Test] Player moves: {player_move.uci()}")
    game.apply_move(player_move)

    # 2. Query Stockfish for Robot's response move
    print("\n[Test] Querying Stockfish for Robot's counter-move...")
    robot_move = game.get_best_engine_move(time_limit=1.0)
    print(f"[Test] Robot Decision: {robot_move.uci()} ({game.board.san(robot_move)})")

    # 3. Generate machine (X, Y, Z) waypoints for the gantry
    waypoints = arm.generate_move_trajectory(game.board, robot_move)

    print("\n[Test] Generated trajectory for the gantry (motor steps):")
    print_waypoints(waypoints)

    # 4. Test a Capture Scenario (e.g. e4 x d5)
    print("\n--------------------------------------------------")
    print(" TESTING PIECE CAPTURE TRAJECTORY (Capture slots)")
    print("--------------------------------------------------")
    test_board = chess.Board("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2")
    capture_move = chess.Move.from_uci("e4d5")  # White pawn takes black pawn on d5
    print_waypoints(arm.generate_move_trajectory(test_board, capture_move))

    game.close()
    print("\n==================================================")
    print(" TEST COMPLETED SUCCESSFULLY!")
    print("==================================================")


if __name__ == "__main__":
    test_pipeline()
