"""Simple shapes of the drone, for training and the plain view: ../assets/drone/*.obj, from drone.blend.

    blender -b --factory-startup drone.blend -P simple.py

One file per part and colour, in metres, in the drone's own frame. Their names are the materials of ../drone_nn/drone.xml.
"""

from pathlib import Path

import bpy
import bmesh

OUT = Path(__file__).resolve().parent.parent / "assets/drone"
# How many triangles each may keep, and what it is made from in the full model.
KEEP = {"arms": 1200, "legs": 400, "base": 4200, "metal": 900, "boards": 160, "motors": 1700, "coils": 500, "propellers": 5200,
        "battery": 420, "camera": 700, "lens": 90, "scanner": 1100, "dome": 260, "wires": 1100, "red": 420, "plug": 60}
FROM = {"drone_carbon": "base", "edge": "base", "print": "base", "plastic": "base", "fan": "base", "strap": "base", "post": "metal", "brass": "metal",
        "alloy": "metal", "nickel": "motors", "band": "motors", "coil": "coils", "propeller": "propellers", "foil": "battery", "foil_plain": "battery",
        "housing": "camera", "barrel": "camera", "lens": "lens", "shell": "scanner", "ring": "scanner", "dome": "dome", "wire_black": "wires",
        "wire_gray": "wires", "wire_red": "red", "xt": "plug"}


def part_of(material, spot):
    if material.startswith("pcb_"):
        return "boards"
    name = FROM.get(material)
    if material in ("drone_carbon", "edge"):
        if 0 <= spot.z <= 0.0051 and min(abs(spot.x), abs(spot.y)) > 0.048:
            return "arms"
        if spot.z < -0.0325 and 0.047 < abs(spot.x) < 0.052:
            return "legs"
    return name


groups = {name: ([], []) for name in KEEP}
for thing in bpy.data.collections["Drone"].all_objects:
    if thing.type != "MESH":
        continue
    mesh, where = thing.data, thing.matrix_world
    mesh.calc_loop_triangles()
    for one in mesh.loop_triangles:
        spots = [where @ mesh.vertices[v].co * 0.01 for v in one.vertices]
        name = part_of(mesh.materials[one.material_index].name, sum(spots[1:], spots[0]) / 3)
        if name:
            corners, faces = groups[name]
            faces.append(range(len(corners), len(corners) + 3))
            corners += [100 * s for s in spots]
OUT.mkdir(exist_ok=True)
for name, (corners, faces) in groups.items():
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(corners, [], [tuple(f) for f in faces])
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.004)
    bm.to_mesh(mesh)
    bm.free()
    thing = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(thing)
    many = len(mesh.polygons)
    less = thing.modifiers.new("Less", "DECIMATE")
    less.ratio = min(1.0, KEEP[name] / many)
    done = thing.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
    done.calc_loop_triangles()
    lines = [f"v {v.co.x / 100:.5f} {v.co.y / 100:.5f} {v.co.z / 100:.5f}" for v in done.vertices]
    lines += ["f " + " ".join(str(v + 1) for v in t.vertices) for t in done.loop_triangles if t.area > 1e-7]
    (OUT / f"{name}.obj").write_text("\n".join(lines) + "\n")
    print(name, many, "to", len(done.loop_triangles))
lens = [thing for thing in bpy.data.objects if thing.type == "MESH" and any(m and m.name == "optic" for m in thing.data.materials)]
for thing in lens:
    zs = [(thing.matrix_world @ v.co).to_tuple(3) for v in thing.data.vertices]
    print("lower lens", min(zs, key=lambda s: s[2]), max(zs, key=lambda s: s[2]), min(x for x, *_ in zs), max(x for x, *_ in zs))
