"""
Render server for the simulator. Runs inside Blender (started by sim/world.py):

    Blender -b --factory-startup --python sim/blender_server.py -- <scene.json>

Builds the scene written by World.build_scene (robot parts grouped under bridge /
carriage / zslide empties, mat, table, floor, gripper markers, the camera), prints
@@READY, then for every stdin line {"offsets": {group: [dx, dy, dz]}, "out": path}
moves the groups, renders with Workbench and prints @@DONE <path>. "quit" ends it.
"""
import json
import sys
import time
import traceback

import bpy
import numpy as np


EXPOSURE = 1.26        # stops: printed paper (textures) comes out as bright as in the real camera;
                       # plain colours are scaled down by the same amount so they look as before
GAIN = 2.0 ** -EXPOSURE


def material(name, color=None, image=None):
    m = bpy.data.materials.new(name)
    if color is not None:
        color = [v * GAIN for v in color]
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    if color is not None:
        m.diffuse_color = (*color, 1.0)
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    if image is not None:
        tex = m.node_tree.nodes.new("ShaderNodeTexImage")
        tex.image = bpy.data.images.load(image)
        tex.interpolation = "Linear"
        m.node_tree.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
        m.node_tree.nodes.active = tex
        m.diffuse_color = (1, 1, 1, 1)
    return m


def quad(name, corners, mat, uvs, parent=None):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(c) for c in corners], [], [(0, 1, 2, 3)])
    uv = me.uv_layers.new()
    for li, loop in enumerate(me.loops):
        uv.data[li].uv = uvs[loop.vertex_index]
    ob = bpy.data.objects.new(name, me)
    ob.data.materials.append(mat)
    bpy.context.scene.collection.objects.link(ob)
    if parent:
        ob.parent = parent
    return ob


def cuboid(name, centre, size, mat, parent=None):
    (cx, cy, cz), (sx, sy, sz) = centre, size
    V = [(cx + dx * sx / 2, cy + dy * sy / 2, cz + dz * sz / 2) for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
    me = bpy.data.meshes.new(name)
    me.from_pydata(V, [], [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)])
    ob = bpy.data.objects.new(name, me)
    ob.data.materials.append(mat)
    ob.color = tuple(mat.diffuse_color)
    bpy.context.scene.collection.objects.link(ob)
    if parent:
        ob.parent = parent
    return ob


def build(scene_json):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    meta = json.load(open(scene_json))
    arr = np.load(scene_json.replace(".json", ".npz"))

    groups = {}
    for g in ("bridge", "carriage", "zslide"):
        e = bpy.data.objects.new(g, None)
        sc.collection.objects.link(e)
        groups[g] = e
    mats = {}
    for o in meta["objects"]:
        V, F = arr[o["key"] + "_v"], arr[o["key"] + "_f"]
        me = bpy.data.meshes.new(o["name"])
        me.from_pydata(V.tolist(), [], F.tolist())
        me.validate()
        ob = bpy.data.objects.new(o["name"], me)
        key = tuple(round(c, 3) for c in o["color"])
        if key not in mats:
            mats[key] = material("c%d" % len(mats), color=o["color"])
        ob.data.materials.append(mats[key])
        ob.color = (*[v * GAIN for v in o["color"]], 1.0)
        sc.collection.objects.link(ob)
        if o["group"] in groups:
            ob.parent = groups[o["group"]]

    # mat (paper with grid, board and corner markers) on a table, floor below
    x0, y0, x1, y1 = meta["mat"]["rect"]
    quad("mat", [(x0, -y0, 0), (x1, -y0, 0), (x1, -y1, 0), (x0, -y1, 0)],
         material("mat", image=meta["mat"]["image"]), {0: (0, 1), 1: (1, 1), 2: (1, 0), 3: (0, 0)})
    tx0, ty0, tx1, ty1 = meta["table"]
    quad("table", [(tx0, -ty0, -0.6), (tx1, -ty0, -0.6), (tx1, -ty1, -0.6), (tx0, -ty1, -0.6)],
         material("table", color=(0.55, 0.36, 0.2)), {i: (0, 0) for i in range(4)})
    quad("floor", [(-3000, 3000, -760), (3000, 3000, -760), (3000, -3000, -760), (-3000, -3000, -760)],
         material("floor", color=(0.42, 0.42, 0.43)), {i: (0, 0) for i in range(4)})
    for i, b in enumerate(meta.get("boxes", [])):          # the frame's profiles
        (cx, cy, cz), (sx, sy, sz) = b["centre"], b["size"]
        V = [(cx + dx * sx / 2, cy + dy * sy / 2, cz + dz * sz / 2)
             for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
        F = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        me = bpy.data.meshes.new(f"frame{i}")
        me.from_pydata(V, [], F)
        ob = bpy.data.objects.new(f"frame{i}", me)
        key = tuple(round(c, 3) for c in b["color"])
        if key not in mats:
            mats[key] = material("c%d" % len(mats), color=b["color"])
        ob.data.materials.append(mats[key])
        ob.color = (*[v * GAIN for v in b["color"]], 1.0)
        sc.collection.objects.link(ob)
    for mk in meta["markers"]:
        quad(f"marker{mk['id']}", mk["corners"], material(f"marker{mk['id']}", image=mk["image"]),
             {0: (0, 1), 1: (1, 1), 2: (1, 0), 3: (0, 0)}, parent=groups["zslide"])

    # camera: pose and pinhole intrinsics from the real one
    c = meta["camera"]
    cam = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    from mathutils import Matrix
    cam.matrix_world = Matrix(c["matrix"])
    cd = cam.data
    cd.sensor_fit = "HORIZONTAL"
    cd.sensor_width = c["sensor_mm"]
    cd.lens = c["lens_mm"]
    cd.shift_x, cd.shift_y = c["shift"]
    cd.clip_start, cd.clip_end = 10, 10000

    # overview camera (whole machine) and a box where the real camera hangs, seen only from it
    from mathutils import Vector
    ov = meta.get("overview")
    extra = {}
    if ov:
        oc = bpy.data.objects.new("overview", bpy.data.cameras.new("overview"))
        sc.collection.objects.link(oc)
        oc.location = Vector(ov["eye"])
        oc.rotation_euler = (Vector(ov["target"]) - Vector(ov["eye"])).to_track_quat("-Z", "Y").to_euler()
        oc.data.lens, oc.data.sensor_width = ov["lens_mm"], 36.0
        oc.data.clip_start, oc.data.clip_end = 10, 20000
        me = bpy.data.meshes.new("cambox")
        s = (40, 30, 30)
        V = [(dx * s[0], dy * s[1], dz * s[2]) for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
        me.from_pydata(V, [], [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)])
        box = bpy.data.objects.new("cambox", me)
        box.data.materials.append(material("cambox", color=(0.05, 0.05, 0.6)))
        box.matrix_world = Matrix(c["matrix"])
        box.hide_render = True
        sc.collection.objects.link(box)
        extra = {"cam": oc, "box": box, "size": ov["size"], "only": [box]}
        bc = meta.get("beacon")
        if bc:
            red = material("beacon", color=bc["color"])
            jx, jy, jh = bc["jaw"]
            # beam: 2 mm square, from the jaws down through the mat (the mat hides the rest)
            extra["only"].append(cuboid("beam", (jx, jy, jh - 1000), (2, 2, 2000), red, groups["zslide"]))
            for k, sz_ in enumerate(((44, 3, 0.6), (3, 44, 0.6))):
                extra["only"].append(cuboid(f"cross{k}", (jx, jy, 0.5), sz_, red, groups["carriage"]))
            extra["only"].append(cuboid("dot", (jx, jy, jh - 2.5), (7, 7, 5), red, groups["zslide"]))
        for ob in extra["only"]:
            ob.hide_render = True

    r = sc.render
    r.engine = "BLENDER_WORKBENCH"
    r.resolution_x, r.resolution_y = c["size"]
    r.resolution_percentage = 100
    r.image_settings.file_format = "BMP"
    r.dither_intensity = 0
    sh = sc.display.shading
    sh.light = "STUDIO"
    sh.color_type = "TEXTURE"
    sh.show_shadows = True
    sh.shadow_intensity = 0.35
    sh.show_cavity = False
    sc.display.light_direction = (0.35, 0.25, 0.9)
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.exposure = EXPOSURE
    sc.display.render_aa = "8"
    groups["_overview"] = extra
    return groups


def main():
    scene_json = sys.argv[sys.argv.index("--") + 1]
    try:
        groups = build(scene_json)
    except Exception:
        print("@@ERR " + traceback.format_exc().replace("\n", " | "), flush=True)
        return
    print("@@READY", flush=True)
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        if line == "quit":
            break
        try:
            job = json.loads(line)
            for g, d in job.get("offsets", {}).items():
                if g in groups:
                    groups[g].location = d
            t = time.time()
            if job.get("main", True):
                bpy.context.scene.render.filepath = job["out"]
                bpy.ops.render.render(write_still=True)
            ex = groups.get("_overview") or {}
            if job.get("overview") and ex:
                sc = bpy.context.scene
                if job.get("view"):                      # orbit: where the 3D view looks from
                    from mathutils import Vector
                    eye, tgt = Vector(job["view"]["eye"]), Vector(job["view"]["target"])
                    ex["cam"].location = eye
                    ex["cam"].rotation_euler = (tgt - eye).to_track_quat("-Z", "Y").to_euler()
                main_cam, size = sc.camera, (sc.render.resolution_x, sc.render.resolution_y)
                sc.camera = ex["cam"]
                sc.render.resolution_x, sc.render.resolution_y = ex["size"]
                for ob in ex["only"]:
                    ob.hide_render = False
                sc.render.filepath = job["overview"]
                bpy.ops.render.render(write_still=True)
                for ob in ex["only"]:
                    ob.hide_render = True
                sc.camera = main_cam
                sc.render.resolution_x, sc.render.resolution_y = size
            print(f"@@DONE {job['out']} {time.time() - t:.2f}", flush=True)
        except Exception:
            print("@@ERR " + traceback.format_exc().replace("\n", " | "), flush=True)


main()
