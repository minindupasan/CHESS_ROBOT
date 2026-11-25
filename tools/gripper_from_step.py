"""
Reads the gripper's CAD assembly (STEP) and writes gripper_body.json: where each ArUco
plate and the jaw centre sit on the gripper, for gripper_tracker.GripperTracker.

Needs OpenCascade's Python bindings (not in the robot's Python):

    python3 -m venv /tmp/occ && /tmp/occ/bin/pip install cadquery-ocp numpy
    /tmp/occ/bin/python tools/gripper_from_step.py "~/Downloads/gripper assembly.step"

What it looks for:
  - parts whose name contains "aruco": thin square plates; the thin side is the marker's
    normal, pointing away from the part the plate is stuck on,
  - the two jaws: the two lowest parts (their tips are the lowest points); the jaw centre
    (TCP) is midway between them at their tips' bottom.

The CAD frame is the robot's: CAD X = mat +x, CAD Y = mat -y, CAD Z = up. The file stores
everything relative to the TCP as mat (x, y, h) millimetres. Marker IDs are kept from the
existing gripper_body.json (by plate name) when there is one.
"""
import datetime
import json
import os
import sys

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(HERE, "gripper_body.json")

# which plate is which (substring of the CAD part name) and the ID printed on it
ROLES = [("hor", "top", 6), ("vert", "back", 4), ("extender", "extender", None)]


def read(path):
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    if r.ReadFile(path) != 1:
        raise SystemExit(f"cannot read {path}")
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"

    parts = []

    def walk(lab, loc):
        if st.IsReference_s(lab):
            ref = TDF_Label()
            st.GetReferredShape_s(lab, ref)
            l2 = loc.Multiplied(st.GetLocation_s(lab))
            if not st.IsAssembly_s(ref):
                b = Bnd_Box()
                BRepBndLib.Add_s(st.GetShape_s(ref).Moved(l2), b)
                if b.IsVoid():                        # an empty body (no geometry)
                    return
                parts.append({"name": name(ref), "instance": name(lab), "bbox": np.float64(b.Get()),
                              "shape": st.GetShape_s(ref).Moved(l2)})
            walk(ref, l2)
        elif st.IsAssembly_s(lab):
            ch = TDF_LabelSequence()
            st.GetComponents_s(lab, ch)
            for i in range(1, ch.Length() + 1):
                walk(ch.Value(i), loc)

    labs = TDF_LabelSequence()
    st.GetFreeShapes(labs)
    for i in range(1, labs.Length() + 1):
        walk(labs.Value(i), TopLoc_Location())
    return parts


def mesh(shape, defl=0.15):
    """Triangles of a shape (CAD mm): V (n, 3), F (m, 3)."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    BRepMesh_IncrementalMesh(shape, defl, False, 0.4, True)
    V, F, n = [], [], 0
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        face = TopoDS.Face_s(ex.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            tr = loc.Transformation()
            for i in range(1, tri.NbNodes() + 1):
                q = tri.Node(i).Transformed(tr)
                V.append((q.X(), q.Y(), q.Z()))
            rev = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                F.append((n + a - 1, n + c - 1, n + b - 1) if rev else (n + a - 1, n + b - 1, n + c - 1))
            n += tri.NbNodes()
        ex.Next()
    return np.float32(V).reshape(-1, 3), np.int32(F).reshape(-1, 3)


def linkage(parts, tcp, jaws):
    """Roles of the moving parts and the four-bar pivots (CAD y, z), as sim/gripper_rig.rig()
    gives them for the old printed gripper: per side the gear-arm turns about A and carries the
    upper link to C; the lower link turns about B to D; the jaw hangs on C and D."""
    yc = float(tcp[1])
    side = lambda p: "L" if (p["bbox"][1] + p["bbox"][4]) / 2 < yc else "R"
    yz = lambda p: np.float64([(p["bbox"][1] + p["bbox"][4]) / 2, (p["bbox"][2] + p["bbox"][5]) / 2])
    links = [p for p in parts if p["name"].lower().startswith("grip part")]
    pins = [p for p in parts if p["name"].lower().startswith("pin")]
    top = max(l["bbox"][5] for l in links)
    upper = [l for l in links if l["bbox"][5] > top - 1.0]
    lower = [l for l in links if l["bbox"][5] <= top - 1.0]
    role = {}
    sides = {}
    for sd in "LR":
        up = [l for l in upper if side(l) == sd]
        lo = [l for l in lower if side(l) == sd]
        inside = lambda l: [yz(p) for p in pins if l["bbox"][1] <= yz(p)[0] <= l["bbox"][4]
                            and l["bbox"][2] <= yz(p)[1] <= l["bbox"][5]]
        A, C = sorted(inside(up[0]), key=lambda v: -v[1])[:2]
        B, D = sorted(inside(lo[0]), key=lambda v: -v[1])[:2]
        sides[sd] = {"A": A.tolist(), "B": B.tolist(), "C": C.tolist(), "D": D.tolist(),
                     "arm_r": float(np.linalg.norm(C - A))}
        for l in up:
            role[id(l)] = "crank" + sd
        for l in lo:
            role[id(l)] = "rocker" + sd
    for p in parts:
        n = p["name"].lower()
        if id(p) in role:
            continue
        if p is jaws[0] or p is jaws[1]:
            role[id(p)] = "finger" + side(p)
        elif n.startswith("gear ") and n.strip() != "gear  3" and "3" not in n:
            role[id(p)] = "crank" + side(p)
        elif n.replace(" ", "") == "gear3" or n.startswith("servo shaft"):
            role[id(p)] = "servo_gear"
        elif n.startswith("servo"):
            role[id(p)] = "servo"
        elif "extender" in n or n.startswith("component92"):
            role[id(p)] = "extender"
        elif n.startswith("pin"):
            c = yz(p)
            near = min(((float(np.linalg.norm(c - np.float64(sides[sd][k]))), sd, k) for sd in "LR" for k in "ABCD"))
            role[id(p)] = ("finger" + near[1]) if near[2] in "CD" and near[0] < 1.0 else "base"
        else:
            role[id(p)] = "base"
    g3 = next(p for p in parts if role.get(id(p)) == "servo_gear" and "gear" in p["name"].lower())
    b = g3["bbox"]
    servo = {"centre": yz(g3).tolist(), "r": float(max(b[4] - b[1], b[5] - b[2]) / 2)}
    tips = {"L": float(jaws[0]["bbox"][4]), "R": float(jaws[1]["bbox"][1]), "z": float(min(jaws[0]["bbox"][2], jaws[1]["bbox"][2]))}
    return role, {"yc": yc, "servo": servo, "sides": sides, "tips": tips}


def overlap(a, b, grow=1.0):
    lo = np.maximum(a[:3] - grow, b[:3])
    hi = np.minimum(a[3:] + grow, b[3:])
    return float(np.prod(np.clip(hi - lo, 0, None)))


def to_mat(v):
    """CAD (X, Y, Z) direction or offset -> mat (x, y, h)."""
    return [float(v[0]), float(-v[1]), float(v[2])]


def main(path):
    parts = read(path)
    plates = [p for p in parts if "aruco" in p["name"].lower()]
    rest = [p for p in parts if "aruco" not in p["name"].lower()]
    if not plates:
        raise SystemExit("no part named 'aruco...' in the assembly")

    # jaws: the two parts reaching lowest
    lows = sorted(rest, key=lambda p: p["bbox"][2])[:2]
    if abs(lows[0]["bbox"][2] - lows[1]["bbox"][2]) > 1.0:
        raise SystemExit(f"cannot tell the two jaws apart: {[p['name'] for p in lows]}")
    ja, jb = sorted(lows, key=lambda p: p["bbox"][1])
    tcp = np.float64([
        (ja["bbox"][0] + ja["bbox"][3] + jb["bbox"][0] + jb["bbox"][3]) / 4,
        (ja["bbox"][4] + jb["bbox"][1]) / 2,          # midway between the inner faces
        min(ja["bbox"][2], jb["bbox"][2]),
    ])
    gap = float(jb["bbox"][1] - ja["bbox"][4])

    try:
        old = {m["part"]: m for m in json.load(open(OUT))["markers"]}
    except (OSError, ValueError, KeyError):
        old = {}

    markers = []
    for p in plates:
        b = p["bbox"]
        size = b[3:] - b[:3]
        ax = int(np.argmin(size))                     # the thin side
        host = max(rest, key=lambda q: overlap(b, q["bbox"]))
        if overlap(b, host["bbox"]) <= 0:
            raise SystemExit(f"{p['name']}: not touching any part")
        hc = (host["bbox"][:3] + host["bbox"][3:]) / 2
        pc = (b[:3] + b[3:]) / 2
        sgn = 1.0 if pc[ax] > hc[ax] else -1.0
        n = np.zeros(3)
        n[ax] = sgn
        face = pc.copy()
        face[ax] = b[3 + ax] if sgn > 0 else b[ax]     # the exposed face's centre
        role, mid = next(((r, i) for key, r, i in ROLES if key in p["name"].lower()), (p["name"], None))
        if p["name"] in old:
            mid = old[p["name"]].get("id", mid)
        side = sorted(np.delete(size, ax))
        markers.append({
            "name": role, "part": p["name"], "id": mid,
            "plate_mm": round(float(side[1]), 2),
            "centre": [round(v, 3) for v in to_mat(face - tcp)],
            "normal": [round(v, 3) for v in to_mat(n)],
            "host": host["name"],
        })

    # meshes by role for the simulator / 3D view, and the linkage
    role, rig = linkage(rest, tcp, (ja, jb))
    arrays, counts = {}, {}
    for p in rest:
        r = role[id(p)]
        V, F = mesh(p["shape"])
        if not len(F):
            continue
        Vs, Fs = arrays.setdefault(r, ([], []))
        Fs.append(F + sum(len(v) for v in Vs))
        Vs.append(V)
        counts[r] = counts.get(r, 0) + len(F)
    npz = os.path.join(HERE, "sim", "gripper_parts.npz")
    np.savez_compressed(npz, **{k + "_" + s: np.concatenate(v[0 if s == "v" else 1]) for k, v in arrays.items() for s in "vf"})
    print("meshes ->", npz, counts)

    out = {
        "_about": "Gripper geometry from the CAD (tools/gripper_from_step.py). centre = marker centre "
                  "minus the jaw centre, normal = the way the printed face looks; both as mat "
                  "(x, y, h) mm with the gripper square to the board (CAD X = mat x, CAD Y = mat -y, "
                  "Z up). The jaw centre (TCP) is midway between the jaws at their tips' bottom. "
                  "id null = learned from the camera (the one unknown marker that moves with the others).",
        "source": os.path.basename(path),
        "generated": datetime.datetime.now().isoformat(timespec="seconds"),
        "tcp_cad": [round(float(v), 3) for v in tcp],
        "jaws": {"parts": [ja["name"], jb["name"]], "gap_mm": round(gap, 2),
                 "length_mm": round(float(ja["bbox"][5] - ja["bbox"][2]), 2),
                 "width_mm": round(float(ja["bbox"][3] - ja["bbox"][0]), 2),
                 "thick_mm": round(float(ja["bbox"][4] - ja["bbox"][1]), 2)},
        "markers": sorted(markers, key=lambda m: m["name"]),
        "rig": dict(rig, roles=sorted(arrays), _about="CAD (y, z) pivots of the jaw linkage, as sim/gripper_rig.rig(); "
                    "meshes per role in sim/gripper_parts.npz (CAD frame)"),
    }
    with open(OUT, "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps(out, indent=1))
    print("->", OUT)


if __name__ == "__main__":
    main(os.path.expanduser(sys.argv[1]))
