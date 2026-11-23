"""
Turns the robot's CAD export (STEP) into the light meshes the simulator draws.

Runs inside FreeCAD (it reads STEP; plain Python can't):

    /Applications/FreeCAD.app/Contents/Resources/bin/freecadcmd -c \
        "import sys; sys.argv=['x', '/path/to/Chess Robot.step']; exec(open('sim/import_step.py').read())"

Writes sim/robot_parts.npz (vertices / triangles per top-level component, CAD
millimetres, as placed in the assembly) and sim/robot_parts.json (names, boxes).
Each component is decimated by clustering its vertices on a grid of about 1/40 of
its size (0.8 - 3 mm): screws, threads and PCB parts melt down, shapes stay.
"""
import json
import os
import sys
import time

import numpy as np
import FreeCAD as App
import Import

src = sys.argv[-1]
here = os.path.dirname(os.path.abspath(sys.argv[0] if sys.argv[0].endswith("import_step.py") else "sim/import_step.py"))
out_npz = os.path.join(here, "robot_parts.npz")


def cluster(V, F, cell):
    """Vertex-clustering decimation: snap to a grid, merge, drop collapsed triangles."""
    q = np.floor(V / cell).astype(np.int64)
    key = q[:, 0] * 73856093 ^ q[:, 1] * 19349663 ^ q[:, 2] * 83492791
    _, first, inv = np.unique(key, return_index=True, return_inverse=True)
    n = len(first)
    acc, cnt = np.zeros((n, 3)), np.zeros(n)
    np.add.at(acc, inv, V)
    np.add.at(cnt, inv, 1)
    G = inv[F]
    ok = (G[:, 0] != G[:, 1]) & (G[:, 1] != G[:, 2]) & (G[:, 0] != G[:, 2])
    G = G[ok]
    _, keep = np.unique(np.sort(G, axis=1), axis=0, return_index=True)
    return (acc / cnt[:, None]).astype(np.float32), G[np.sort(keep)].astype(np.int32)


t0 = time.time()
doc = App.newDocument("robot")
Import.insert(src, doc.Name)
root = [o for o in doc.Objects if not o.InList][0]
print(f"read {src} in {time.time() - t0:.0f} s", flush=True)

arrays, info = {}, []
for o in root.Group:
    try:
        sh = o.Shape
        if sh.isNull():
            continue
        bb = sh.BoundBox
        v, f = sh.tessellate(max(0.3, bb.DiagonalLength / 150.0))
        if not f:
            continue
        V = np.array([[p.x, p.y, p.z] for p in v], np.float32)
        size = max(bb.XLength, bb.YLength, bb.ZLength)
        V, F = cluster(V, np.array(f, np.int32), float(np.clip(size / 40, 0.8, 3.0)))
        key = "p%03d" % len(info)
        arrays[key + "_v"], arrays[key + "_f"] = V, F
        info.append({"key": key, "name": o.Label, "tris": len(F),
                     "bbox": [round(x, 2) for x in (bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax)]})
    except Exception as e:  # a broken body should not stop the rest
        print("skipped", o.Label, e, flush=True)

np.savez_compressed(out_npz, **arrays)
with open(out_npz.replace(".npz", ".json"), "w") as fh:
    json.dump(info, fh, indent=1)
print(f"{len(info)} components, {sum(i['tris'] for i in info)} triangles -> {out_npz}", flush=True)
