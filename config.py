"""
Configuration settings for Chessboard Computer Vision & Gantry Robot Controller
Designed for Raspberry Pi 4 Model B (Headless Server)
"""

import os
import shutil

# ==================== CAMERA CONFIGURATION ====================
CAMERA_INDEX = 0             # 0 for default USB camera, or path to test image/video
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
WARPED_BOARD_SIZE = 800      # Rectified board size in pixels (each square is 100x100)

# ==================== GANTRY (Arduino Uno + CNC Shield V3) ====================
# The robot is a 3-axis Cartesian gantry running firmware/chess_robot/chess_robot.ino.
# Board geometry (a1 / h8 / park / Z heights, in motor steps) is NOT set here:
# calibrate it from the dashboard's Board calibration card, which saves
# gantry_calibration.json (see arm_kinematics.py for the defaults).

# Serial port for the Arduino Uno (auto-detected if None):
#   Raspberry Pi: /dev/ttyACM0 or /dev/ttyUSB0    macOS: /dev/cu.usbserial-* or /dev/cu.usbmodem*
# With no board found, game_server.py runs a built-in simulator instead.
SERIAL_PORT = None
SERIAL_BAUDRATE = 115200     # must match the firmware

# ==================== STOCKFISH ENGINE CONFIG ====================
def _find_stockfish():
    # PATH first, then the usual install spots (a server started from an IDE often has no /opt/homebrew/bin on PATH)
    for p in (shutil.which("stockfish"), "/opt/homebrew/bin/stockfish", "/usr/local/bin/stockfish",
              "/usr/games/stockfish", "/usr/bin/stockfish"):
        if p and __import__("os").path.exists(p):
            return p
    return "/usr/games/stockfish"


STOCKFISH_PATH = _find_stockfish()   # apt / brew install stockfish
ENGINE_SKILL_LEVEL = 10      # 0 (easy) to 20 (grandmaster)
ENGINE_THINK_TIME = 1.0      # Seconds to think per move

# ==================== WEB DASHBOARD CONFIG ====================
WEB_PORT = 5000


# ==================== GAME FLOW ====================
# True: nobody touches the pieces - the player taps a move on screen and the robot
# picks and places it, then plays its own reply. False: the player moves on the mat
# and the camera works out which move it was.
ROBOT_MOVES_PLAYER = True
