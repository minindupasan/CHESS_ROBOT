"""
Chess Engine & Game Logic Module
Manages board state, move legality, FEN string, and Stockfish AI calculation.
"""

import chess
import chess.engine
import os
import config

class ChessGame:
    def __init__(self, stockfish_path=config.STOCKFISH_PATH):
        self.board = chess.Board()
        self.stockfish_path = stockfish_path
        self.engine = None
        self.last_eval = None        # last Stockfish score, White's view: {"cp": int} or {"mate": int}
        self.init_engine()

    def init_engine(self):
        """Initializes the Stockfish engine process."""
        if os.path.exists(self.stockfish_path):
            try:
                self.engine = chess.engine.SimpleEngine.popen_uci(self.stockfish_path)
                self.engine.configure({"Skill Level": config.ENGINE_SKILL_LEVEL})
                print(f"[ChessEngine] Stockfish engine loaded successfully from {self.stockfish_path}")
            except Exception as e:
                print(f"[ChessEngine] Failed to initialize Stockfish: {e}")
                self.engine = None
        else:
            print(f"[ChessEngine] Stockfish binary not found at {self.stockfish_path}. Using random legal fallback.")

    def get_legal_moves(self):
        """Returns the list of currently legal moves."""
        return list(self.board.legal_moves)

    def is_player_turn(self, player_color=chess.WHITE):
        """Returns True if it is the human player's turn to move."""
        return self.board.turn == player_color

    def apply_move(self, move):
        """Applies a legal move to the chess board."""
        if move in self.board.legal_moves:
            san = self.board.san(move)
            self.board.push(move)
            print(f"[ChessGame] Move played: {move.uci()} ({san})")
            return True, san
        return False, None

    def get_best_engine_move(self, time_limit=config.ENGINE_THINK_TIME):
        """Queries Stockfish for the robot's best counter-move."""
        if self.board.is_game_over():
            return None

        if self.engine is not None:
            try:
                result = self.engine.play(self.board, chess.engine.Limit(time=time_limit),
                                          info=chess.engine.INFO_SCORE)
                score = result.info.get("score")
                if score is not None:
                    w = score.white()
                    self.last_eval = {"mate": w.mate()} if w.is_mate() else {"cp": w.score()}
                return result.move
            except Exception as e:
                print(f"[ChessEngine] Engine query error: {e}")

        # No Stockfish: a small material + position search, so it still plays sensible chess
        return fallback_move(self.board)

    def is_game_over(self):
        return self.board.is_game_over()

    def get_status_text(self):
        if self.board.is_checkmate():
            winner = "Black" if self.board.turn == chess.WHITE else "White"
            return f"Checkmate! {winner} wins."
        if self.board.is_stalemate():
            return "Draw by stalemate."
        if self.board.is_check():
            turn = "White" if self.board.turn == chess.WHITE else "Black"
            return f"Check! {turn}'s turn."
        turn = "White" if self.board.turn == chess.WHITE else "Black"
        return f"{turn} to move."

    def close(self):
        if self.engine is not None:
            self.engine.quit()


# ───── fallback engine (only used when Stockfish is missing) ─────
import random
import time as _time

_VAL = {chess.PAWN: 100, chess.KNIGHT: 320, chess.BISHOP: 330, chess.ROOK: 500, chess.QUEEN: 900, chess.KING: 0}
# piece-square tables from White's side, a1 = index 0
_PST = {
    chess.PAWN: [0]*8 + [5, 10, 10, -20, -20, 10, 10, 5] + [5, -5, -10, 0, 0, -10, -5, 5] + [0, 0, 0, 20, 20, 0, 0, 0]
                + [5, 5, 10, 25, 25, 10, 5, 5] + [10, 10, 20, 30, 30, 20, 10, 10] + [50]*8 + [0]*8,
    chess.KNIGHT: [-50, -40, -30, -30, -30, -30, -40, -50, -40, -20, 0, 5, 5, 0, -20, -40, -30, 5, 10, 15, 15, 10, 5, -30,
                   -30, 0, 15, 20, 20, 15, 0, -30, -30, 5, 15, 20, 20, 15, 5, -30, -30, 0, 10, 15, 15, 10, 0, -30,
                   -40, -20, 0, 0, 0, 0, -20, -40, -50, -40, -30, -30, -30, -30, -40, -50],
    chess.BISHOP: [-20, -10, -10, -10, -10, -10, -10, -20, -10, 5, 0, 0, 0, 0, 5, -10, -10, 10, 10, 10, 10, 10, 10, -10,
                   -10, 0, 10, 10, 10, 10, 0, -10, -10, 5, 5, 10, 10, 5, 5, -10, -10, 0, 5, 10, 10, 5, 0, -10,
                   -10, 0, 0, 0, 0, 0, 0, -10, -20, -10, -10, -10, -10, -10, -10, -20],
    chess.ROOK: [0, 0, 0, 5, 5, 0, 0, 0] + [-5, 0, 0, 0, 0, 0, 0, -5]*5 + [5, 10, 10, 10, 10, 10, 10, 5] + [0]*8,
    chess.QUEEN: [-20, -10, -10, -5, -5, -10, -10, -20] + [-10, 0, 5, 0, 0, 0, 0, -10] + [-10, 5, 5, 5, 5, 5, 0, -10]
                 + [0, 0, 5, 5, 5, 5, 0, -5] + [-5, 0, 5, 5, 5, 5, 0, -5] + [-10, 0, 5, 5, 5, 5, 0, -10]
                 + [-10, 0, 0, 0, 0, 0, 0, -10] + [-20, -10, -10, -5, -5, -10, -10, -20],
    chess.KING: [20, 30, 10, 0, 0, 10, 30, 20, 20, 20, 0, 0, 0, 0, 20, 20] + [-10, -20, -20, -20, -20, -20, -20, -10]
                + [-20, -30, -30, -40, -40, -30, -30, -20] + [-30, -40, -40, -50, -50, -40, -40, -30]*4,
}


def _eval(b):
    """Score from the side to move's view."""
    if b.is_checkmate():
        return -99999
    if b.is_stalemate() or b.is_insufficient_material():
        return 0
    s = 0
    for sq, pc in b.piece_map().items():
        i = sq if pc.color == chess.WHITE else chess.square_mirror(sq)
        v = _VAL[pc.piece_type] + _PST[pc.piece_type][i]
        s += v if pc.color == chess.WHITE else -v
    return s if b.turn == chess.WHITE else -s


def _ordered(b):
    def key(m):
        k = 0
        if b.is_capture(m):
            vic = b.piece_at(m.to_square)
            att = b.piece_at(m.from_square)
            k += 10 * (_VAL[vic.piece_type] if vic else 100) - (_VAL[att.piece_type] if att else 0)
        if m.promotion:
            k += 800
        return -k
    return sorted(b.legal_moves, key=key)


def _quiesce(b, alpha, beta, depth=0):
    stand = _eval(b)
    if stand >= beta or depth > 6:
        return stand
    alpha = max(alpha, stand)
    for m in _ordered(b):
        if not b.is_capture(m):
            continue
        b.push(m)
        sc = -_quiesce(b, -beta, -alpha, depth + 1)
        b.pop()
        if sc >= beta:
            return sc
        alpha = max(alpha, sc)
    return alpha


def _search(b, depth, alpha, beta, deadline):
    if b.is_game_over():
        return _eval(b)
    if depth == 0:
        return _quiesce(b, alpha, beta)
    best = -10**9
    for m in _ordered(b):
        b.push(m)
        sc = -_search(b, depth - 1, -beta, -alpha, deadline)
        b.pop()
        best = max(best, sc)
        alpha = max(alpha, sc)
        if alpha >= beta or _time.time() > deadline:
            break
    return best


def fallback_move(board, think=1.5):
    """Iterative-deepening alpha-beta with a quiescence search; random tie-break so it doesn't repeat itself."""
    legal = list(board.legal_moves)
    if not legal:
        return None
    b = board.copy()
    deadline = _time.time() + think
    best = random.choice(legal)
    for depth in (1, 2, 3):
        scored = []
        for m in _ordered(b):
            b.push(m)
            scored.append((-_search(b, depth - 1, -10**9, 10**9, deadline + 5), m))
            b.pop()
            if _time.time() > deadline and depth > 1:
                break
        else:
            top = max(s for s, _ in scored)
            best = random.choice([m for s, m in scored if s >= top - 8])
            continue
        break
    return best
