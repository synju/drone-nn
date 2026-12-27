"""Renders the finished pictures: blender -b drone.blend -P render.py [-- Hero Close-up Top]"""
import sys
from pathlib import Path

import bpy

prefs = bpy.context.preferences.addons["cycles"].preferences
prefs.compute_device_type = "OPTIX"
prefs.get_devices()
for device in prefs.devices:
    device.use = device.type == "OPTIX"
scene = bpy.context.scene
names = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else ["Hero", "Close-up", "Top"]
for name in names:
    scene.camera = bpy.data.objects[name]
    scene.render.filepath = str(Path(__file__).resolve().parent / "renders" / f"{name}.png")
    bpy.ops.render.render(write_still=True)
