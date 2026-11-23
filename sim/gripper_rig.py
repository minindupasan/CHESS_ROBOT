"""
The real printed gripper (sim/gripper_real.stl) as moving parts, for animating the jaws.

Mechanism (seen face-on, CAD y across, z up): the servo turns a small gear, which turns the
left gear-arm; that meshes with the right gear-arm (they turn opposite ways). Each gear-arm
(crank A -> C) and a lower link (rocker B -> D) form a four-bar whose coupler is a finger, so
the fingers swing in and out while staying nearly upright.

rig(X, F) -> parts (role, triangle mask, joint) and pivots, all in the CAD frame;
solve(rig, crank_deg) -> per side: crank, rocker and finger poses (angles about +x, deg).
"""
import math

import numpy as np


def components(V, F):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]]])
    g = coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(V), len(V)))
    _, lab = connected_components(g, directed=False)
    return lab[F[:, 0]]


def load_stl(path):
    import struct
    b = open(path, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    S = a["v"].reshape(-1, 3).astype(np.float64)
    u, inv = np.unique(np.round(S, 3), axis=0, return_inverse=True)
    return u, inv.ravel().reshape(-1, 3)


def _circle(P):
    """Least-squares circle through 2D points: centre, radius."""
    A = np.column_stack([2 * P, np.ones(len(P))])
    b = (P ** 2).sum(1)
    c, *_ = np.linalg.lstsq(A, b, rcond=None)
    return c[:2], math.sqrt(c[2] + c[:2] @ c[:2])


def _eyes(P):
    """The two hole centres of a straight link (2D points of its vertices)."""
    m = P.mean(0)
    w, v = np.linalg.eigh(np.cov((P - m).T))
    ax = v[:, -1]
    s = (P - m) @ ax
    out = []
    for end in (s.min(), s.max()):
        c = m + ax * (end - 3.2 * np.sign(end))
        for _ in range(4):                    # the hole: the inner ring of vertices round c
            d = np.linalg.norm(P - c, axis=1)
            ring = P[(d < 2.6)]
            if len(ring) < 6:
                break
            c, r = _circle(ring)
        out.append(c)
    return out


def rig(V, F):
    """Roles of the gripper's parts and its pivots (CAD y, z)."""
    lab = components(V, F)
    comps = []
    for c in np.unique(lab):
        m = lab == c
        P = V[np.unique(F[m])]
        comps.append({"mask": m, "P": P, "n": int(m.sum()), "lo": P.min(0), "hi": P.max(0)})
    base = max(comps, key=lambda c: c["n"])
    yc = (base["lo"][1] + base["hi"][1]) / 2           # the gripper's middle (across)
    fingers = sorted([c for c in comps if c["lo"][2] < base["lo"][2] - 30], key=lambda c: c["lo"][1])
    rest = [c for c in comps if c is not base and all(c is not f for f in fingers)]
    sz = lambda c: c["hi"] - c["lo"]
    gears = [c for c in rest if sz(c)[1] > 18 and sz(c)[2] > 18 and c["n"] > 1000]
    servo = min(gears, key=lambda c: sz(c)[1] * sz(c)[2])           # the small round one
    arms = sorted([c for c in gears if c is not servo], key=lambda c: c["lo"][1])
    links = [c for c in rest if all(c is not g for g in gears)]
    # links: upper ones run from the gear pivots, lower ones from the base pivots below
    top = sorted(links, key=lambda c: -c["hi"][2])
    upper, lower = top[:2], top[2:]
    out = {"yc": float(yc), "parts": [{"role": "base", "mask": base["mask"]},
                                      {"role": "servo_gear", "mask": servo["mask"]}]}
    sg_c, sg_r = _circle(servo["P"][:, 1:][np.linalg.norm(servo["P"][:, 1:] - servo["P"][:, 1:].mean(0), axis=1) >
                                         0.9 * np.linalg.norm(servo["P"][:, 1:] - servo["P"][:, 1:].mean(0), axis=1).max()])
    out["servo"] = {"centre": sg_c.tolist(), "r": float(sg_r)}
    sides = {}
    for side, sgn in (("L", -1), ("R", 1)):
        on = lambda c: (((c["lo"][1] + c["hi"][1]) / 2 - yc) * sgn) > 0
        ups = [c for c in upper if on(c)]
        los = [c for c in lower if on(c)]
        arm = arms[0] if side == "L" else arms[1]
        fin = fingers[0] if side == "L" else fingers[1]
        e = _eyes(ups[0]["P"][:, 1:])
        A, C = sorted(e, key=lambda p: -p[1])           # A: the higher eye (gear pivot)
        e = [_eyes(c["P"][:, 1:]) for c in los]
        e = np.mean([sorted(x, key=lambda p: -p[1]) for x in e], axis=0)
        B, D = e[0], e[1]
        ar = float(np.linalg.norm(arm["P"][:, 1:] - A, axis=1)[np.abs(arm["P"][:, 2] - A[1]) < 25].max())
        sides[side] = {"A": A.tolist(), "B": B.tolist(), "C": C.tolist(), "D": D.tolist(), "arm_r": ar}
        out["parts"] += [{"role": f"crank{side}", "mask": arm["mask"]}] + \
                        [{"role": f"crank{side}", "mask": c["mask"]} for c in ups] + \
                        [{"role": f"rocker{side}", "mask": c["mask"]} for c in los] + \
                        [{"role": f"finger{side}", "mask": fin["mask"]}]
    out["sides"] = sides
    # inner faces of the fingers' tips: the jaw gap
    fl, fr = fingers
    out["tips"] = {"L": float(fl["hi"][1]), "R": float(fr["lo"][1]), "z": float(min(fl["lo"][2], fr["lo"][2]))}
    return out


def _rot(p, c, a):
    ca, sa = math.cos(a), math.sin(a)
    d = np.asarray(p) - c
    return c + np.array([ca * d[0] - sa * d[1], sa * d[0] + ca * d[1]])


def solve_side(s, phi_deg):
    """Crank turned by phi (deg, about +x): crank, rocker angle, finger (rotation, C -> C')."""
    A, B, C0, D0 = (np.float64(s[k]) for k in "ABCD")
    phi = math.radians(phi_deg)
    C = _rot(C0, A, phi)
    rb, rc = np.linalg.norm(D0 - B), np.linalg.norm(D0 - C0)
    d = np.linalg.norm(C - B)
    if d > rb + rc or d < abs(rb - rc):
        return None
    a = (rb * rb - rc * rc + d * d) / (2 * d)
    h = math.sqrt(max(0.0, rb * rb - a * a))
    m = B + a * (C - B) / d
    perp = np.array([-(C - B)[1], (C - B)[0]]) / d
    D = min((m + h * perp, m - h * perp), key=lambda p: np.linalg.norm(p - D0))
    ang = lambda v: math.atan2(v[1], v[0])
    rocker = math.degrees(ang(D - B) - ang(D0 - B))
    psi = math.degrees(ang(D - C) - ang(D0 - C0))
    return {"crank": phi_deg, "rocker": rocker, "finger": psi, "C": C.tolist(), "C0": C0.tolist()}


def tip_y(rg, side, phi):
    """Inner tip edge (CAD y) of a finger with its crank turned by phi."""
    s = rg["sides"][side]
    r = solve_side(s, phi)
    if r is None:
        return None
    C0, C = np.float64(r["C0"]), np.float64(r["C"])
    tip = np.array([rg["tips"][side], rg["tips"]["z"]])
    return float(_rot(tip, C0, math.radians(r["finger"]))[0] + (C - C0)[0])


def gap(rg, phi):
    """Jaw gap (mm) with the left crank at +phi and the right at -phi."""
    l, r = tip_y(rg, "L", phi), tip_y(rg, "R", -phi)
    return None if l is None or r is None else r - l
