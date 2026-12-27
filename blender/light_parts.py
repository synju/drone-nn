"""Saves the drone's two lights by themselves, for rooms made before the drone had them
(gui/live_view/lights.js puts them on). Run it again after changing them in build_drone.py:

    blender -b drone.blend -P light_parts.py
"""

import json
import sys
from pathlib import Path

import bpy
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "gui" / "live_view" / "lights"
sys.path.insert(0, str(Path.home() / "Projects" / "asset-library"))
import fine

OUT.mkdir(exist_ok=True)
seen = bpy.context.evaluated_depsgraph_get()
found = {}                                  # material: its corners, 8 numbers each
for thing in bpy.data.objects:
    if thing.type != "MESH" or not thing.name.startswith(("Front light", "Lower light")):
        continue
    mesh = thing.evaluated_get(seen).data
    where = np.array(thing.matrix_world)
    turn = np.linalg.inv(where[:3, :3]).T
    points = np.array([v.co for v in mesh.vertices]) @ where[:3, :3].T + where[:3, 3]
    ways = np.array([n.vector for n in mesh.corner_normals]) @ turn.T
    ways /= np.linalg.norm(ways, axis=1, keepdims=True)
    uv = np.array([u.vector for u in mesh.uv_layers.active.uv])
    corner = np.array([mesh.loops[k].vertex_index for k in range(len(mesh.loops))])
    every = np.hstack([points[corner] * 0.01, ways, uv]).astype(np.float32)     # 1 unit = 10 mm
    for part in mesh.loop_triangles:
        found.setdefault(mesh.materials[part.material_index].original, []).append(every[list(part.loops)])

materials, rows, index, start = [], [], [], 0
for material, parts in found.items():
    own, back = np.unique(np.round(np.concatenate(parts), 7), axis=0, return_inverse=True)
    index.append(back.reshape(-1) + sum(len(r) for r in rows))
    rows.append(own)
    materials.append({**fine.words_of(material, OUT), "start": start, "count": back.size})
    start += back.size
rows, index = np.concatenate(rows).astype(np.float32), np.concatenate(index).astype(np.uint32)
(OUT / "model.bin").write_bytes(rows[:, :3].tobytes() + rows[:, 3:6].tobytes() + rows[:, 6:].tobytes() + index.tobytes())
(OUT / "model.json").write_text(json.dumps({"points": len(rows), "corners": len(index), "materials": materials}, indent=1, default=list))
print("lights:", len(rows), "points,", len(index) // 3, "triangles", rows[:, :3].min(0), rows[:, :3].max(0))
