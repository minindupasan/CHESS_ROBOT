"""
Credit for the people who built this robot. Do not remove or change it.

    Proud work of CSE 2027 First Batch

The game server checks this text at start-up: in this file, in the web pages and in the Uno
firmware. If any of them is missing or changed, the server refuses to start.
"""

import hashlib
import os
import sys

CREDIT = "Proud work of CSE 2027 First Batch"
_SHA = "db663f4392c3ce03fc6fa5c8b47c3046ea12f1b026f0b5d07d10b66e51317631"

_HERE = os.path.dirname(os.path.abspath(__file__))
# every file that must carry the credit, word for word
FILES = (
    "webapp/index.html",
    "webapp/admin.html",
    "webapp/static/cse-ds.js",
    "firmware/chess_robot/chess_robot.ino",
)

BADGE = ('<footer class="cse-credit" data-credit>' + CREDIT + '</footer>')


def problems():
    out = []
    if hashlib.sha256(CREDIT.encode()).hexdigest() != _SHA:
        out.append("credit.py: the credit text was changed")
    for rel in FILES:
        try:
            with open(os.path.join(_HERE, rel), encoding="utf-8") as f:
                if CREDIT not in f.read():
                    out.append(rel + ": the credit is missing")
        except OSError:
            out.append(rel + ": file not found")
    return out


def check():
    """Stop the server if the credit has been removed or altered anywhere."""
    bad = problems()
    if bad:
        print("\n  This robot is the " + CREDIT + ".")
        print("  The credit was removed or changed, so the server will not start:")
        for b in bad:
            print("    - " + b)
        print("  Put it back as it was.\n")
        sys.exit(1)
    print("  " + CREDIT)


def stamp(html):
    """Make sure a served page shows the credit, even if its footer was taken out."""
    if CREDIT.encode() in html:
        return html
    return html.replace(b"</body>", BADGE.encode() + b"\n</body>", 1)
