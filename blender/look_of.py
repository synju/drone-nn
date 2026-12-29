"""Takes the look of a drone out of its Blender file, for the engine: assets/looks/<drone>/ gets its shapes, materials and pictures.
The engine loads that by itself, so rooms need not be made again when a drone changes or is added.

    blender -b --factory-startup -P look_of.py -- super drone.blend

The Blender file has it in a collection "Drone", x forward, y left, z up, its middle at 0, 1 unit = 10 mm. What each material belongs to
and what turns, its file in drone_nn/drones/ says (look_part, look_turns). The clear lens of the light below is a material called "optic".
"""

import shutil
import sys
from pathlib import Path

import bpy
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(Path.home() / "Projects/asset-library")]
import fine  # noqa: E402
from drone_nn import drones  # noqa: E402

LENS = "optic"


def triangles_of(blend, folder):
    """(n, 3, 9) corners in metres: place, normal, place in its picture, near an edge; (n,) their material; the materials in words."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with bpy.data.libraries.load(str(blend)) as (_, wanted):
        wanted.collections = ["Drone"]
    flying = bpy.data.objects.new("Drone", None)
    bpy.context.scene.collection.objects.link(flying)
    flying.instance_type, flying.instance_collection, flying.scale = "COLLECTION", wanted.collections[0], (0.01, 0.01, 0.01)
    bpy.context.view_layer.update()
    materials, corners, kinds = [], [], []
    for one in bpy.context.evaluated_depsgraph_get().object_instances:
        thing = one.object
        if thing.type not in ("MESH", "FONT"):
            continue
        mesh = thing.data if thing.type == "MESH" else thing.to_mesh()
        for slot in mesh.materials:
            if slot and slot.original not in materials:
                materials.append(slot.original)
        slot = np.array([materials.index(s.original) for s in mesh.materials if s] or [0], np.int32)
        if got := fine.corners_of(thing, one.matrix_world, slot, mesh):
            corners.append(got[0])
            kinds.append(got[1])
        if thing.type == "FONT":
            thing.to_mesh_clear()
    return np.concatenate(corners), np.concatenate(kinds), [fine.words_of(material, folder) for material in materials]


def main():
    key, blend = sys.argv[sys.argv.index("--") + 1:]
    drone, folder = drones.named(key), Path(drones.LOOKS) / key
    fresh = folder.with_name(key + ".new")
    shutil.rmtree(fresh, ignore_errors=True)
    fresh.mkdir(parents=True)
    corners, kinds, words = triangles_of(Path(blend).resolve(), fresh)
    parts = list(drone.PARTS)
    middle = corners[:, :, :3].mean(1)
    motor = np.where(middle[:, 0] > 0, np.where(middle[:, 1] < 0, 0, 3), np.where(middle[:, 1] < 0, 1, 2))
    away = np.hypot(np.abs(middle[:, 0]) - drone.ARM_LENGTH, np.abs(middle[:, 1]) - drone.ARM_LENGTH)

    # Which shape each triangle is in: 0 what does not turn, 1 to 4 the middles of the propellers, 5 to 8 their blades; and which part.
    shape, part = np.zeros(len(kinds), int), np.full(len(kinds), -1)
    for t, kind in enumerate(kinds):
        name = words[kind]["name"]
        turns = drone.look_turns(name, away[t])
        shape[t] = {None: 0, "middle": 1 + motor[t], "blades": 5 + motor[t]}[turns]
        of = drone.look_part(name, middle[t])
        part[t] = parts.index(of) if of else -1

    glass = np.array([w["kind"] == "glass" for w in words])
    lines, points, faces = [], [], []
    for w in words:
        tint = w.get("tint", (1, 1, 1))
        numbers = (*w["colour"], w["rough"], w.get("metal", 0.0), *tint, w.get("glow", 0.0))
        lines.append(" ".join(("material", w["kind"], *(f"{v:.6g}" for v in numbers), w.get("picture") or "-")))
    for k in range(9):
        mine = np.flatnonzero(shape == k)
        order = mine[np.lexsort((part[mine], kinds[mine], glass[kinds[mine]]))]         # glass last
        point, face = np.unique(corners[order].reshape(-1, 9), axis=0, return_inverse=True)
        points.append(point.astype("<f4"))
        faces.append(face.astype("<u4").ravel())
        lines.append(f"shape {len(point)} {face.size}")
        same = np.flatnonzero(np.diff(kinds[order], prepend=-1) | np.diff(part[order], prepend=-2))
        for a, b in zip(same, (*same[1:], len(order))):
            name = words[kinds[order[a]]]["name"]
            lines.append(f"part {kinds[order[a]]} {3 * a} {3 * (b - a)} {part[order[a]]} {int(name in drone.LOOK_PRINTED)} {int(name == LENS)}")
    (fresh / "look.txt").write_text("\n".join(lines) + "\n")
    with open(fresh / "look.bin", "wb") as file:
        for point, face in zip(points, faces):
            file.write(point.tobytes() + face.tobytes())
    if folder.exists():
        shutil.rmtree(folder)
    fresh.rename(folder)
    print(f"{folder}: {len(kinds)} triangles, {sum(map(len, points))} corners, {len(words)} materials, {[int((shape == k).sum()) for k in range(9)]}")


main()
