"""Builds the drone in Blender: the frame of the SUPER drone with an all-round laser scanner, a computer
and the camera of FAST-LIVO2. Every part, size and source is in ../drone.md.

    blender -b --factory-startup -P build_drone.py                          writes drone.blend
    blender -b --factory-startup -P build_drone.py -- preview FOLDER Hero   and pictures, see studio() in shapes.py

Sizes are in millimetres here and 1 Blender unit = 10 mm there. x is forward, y left, z up, from the
middle of the main plate's underside. The plates' outlines and the battery holder come from their makers' own
CAD files, in ../assets/super_frame.
"""

import json
import math
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from boards import Board, render  # noqa: E402
from shapes import (MATS, S, Part, board_material, flat, label, led, material, plate, printed_material,  # noqa: E402
                    rounded, settings, solder_on, spot_lens, studio, use_graphics_card, zones)

FRAME = HERE.parent / "assets/super_frame"
ARM = 99.0                                  # motors ahead and to the side of the middle
ROTORS = ((ARM, -ARM, 1), (-ARM, -ARM, -1), (-ARM, ARM, 1), (ARM, ARM, -1))     # 1 = turns left, seen from above
MAIN, TOP, BELOW = (0, 5), (45, 48), (-32, -30)     # the three plates' undersides and tops
PROP = -27.6                                # the middle of the propellers
BATTERY = (-30.0, 0.0, -65.5)
CAMERA = (95.0, 0.0, 27.5)
UNDER = Matrix.Rotation(math.pi, 4, "X")    # what faces down


# ---- materials --------------------------------------------------------------- #
def weave():
    """Carbon cloth: threads that pass over two and under two, 1 mm wide. One piece is 8 mm."""
    cells = []
    for i in range(8):
        for j in range(8):
            over = (i + j) % 4 < 2
            shade, way = ("#1d1f22", "url(#u)") if over else ("#0c0d0f", "url(#v)")
            cells.append(f'<rect x="{i}" y="{j}" width="1.01" height="1.01" fill="{shade}"/>'
                         f'<rect x="{i}" y="{j}" width="1.01" height="1.01" fill="{way}"/>')
    render('<svg xmlns="http://www.w3.org/2000/svg" width="256" height="256" viewBox="0 0 8 8"><defs>'
           '<linearGradient id="u"><stop offset="0" stop-opacity=".45"/><stop offset=".5" stop-opacity="0"/><stop offset="1" stop-opacity=".45"/></linearGradient>'
           '<linearGradient id="v" x2="0" y2="1"><stop offset="0" stop-opacity=".5"/><stop offset=".5" stop-opacity="0"/><stop offset="1" stop-opacity=".5"/></linearGradient>'
           f'</defs>{"".join(cells)}</svg>', "carbon").wait()


def battery_wrap():
    """The battery's printed sleeve, one long side: 140 x 33 mm."""
    render('<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="264" viewBox="0 0 140 33">'
           '<rect width="140" height="33" fill="#17181b"/><path d="M0 0H52L38 33H0z" fill="#2c2f35"/><path d="M52 0h7L45 33h-7z" fill="#1d63c4"/>'
           '<path d="M61 0h2L49 33h-2z" fill="#d9dadd"/><g font-family="DejaVu Sans" font-weight="bold" fill="#e4e5e8">'
           '<text x="66" y="13" font-size="9">3300 mAh</text><text x="66" y="21.5" font-size="5.2">6S  22.2 V  73.3 Wh</text>'
           '<text x="66" y="28.5" font-size="4.2" fill="#9ea3ab">50C  LiPo  charge to 25.2 V</text><text x="6" y="14" font-size="7">LiPo</text>'
           '<text x="6" y="21" font-size="3.2" fill="#aeb3bb">433 g  140x44x33</text></g>'
           '<path d="M127 8l7 12h-14z" fill="none" stroke="#e0b020" stroke-width="1.1"/><path d="M127 12v4M127 17.4v.9" stroke="#e0b020" stroke-width="1.1"/>'
           '</svg>', "battery").wait()


def make_materials():
    weave()
    battery_wrap()
    printed_material("drone_carbon", "carbon", 0.34, 0.0).node_tree.nodes["Principled BSDF"].inputs["Coat Weight"].default_value = 0.35
    printed_material("foil", "battery", 0.36, 0.0)
    for name, colour, rough, metal in (
            ("edge", (0.012, 0.012, 0.013), 0.62, 0), ("foil_plain", (0.009, 0.0095, 0.011), 0.36, 0),
            ("print", (0.014, 0.014, 0.015), 0.58, 0), ("shell", (0.50, 0.52, 0.55), 0.36, 0.55), ("dome", (0.012, 0.07, 0.30), 0.045, 0.9),
            ("ring", (0.62, 0.64, 0.66), 0.28, 0.9), ("nickel", (0.012, 0.012, 0.013), 0.27, 0.35), ("band", (0.42, 0.41, 0.40), 0.24, 1),
            ("coil", (0.62, 0.22, 0.07), 0.32, 1), ("steel", (0.60, 0.60, 0.61), 0.24, 1), ("nut", (0.55, 0.55, 0.56), 0.26, 1),
            ("screw", (0.03, 0.03, 0.032), 0.32, 0.8), ("post", (0.46, 0.47, 0.49), 0.30, 1), ("brass", (0.80, 0.56, 0.22), 0.25, 1),
            ("gold", (0.94, 0.70, 0.32), 0.22, 1), ("tin", (0.74, 0.73, 0.70), 0.28, 1), ("alloy", (0.55, 0.56, 0.57), 0.38, 0.85),
            ("copper", (0.72, 0.33, 0.16), 0.28, 1), ("propeller", (0.44, 0.45, 0.47), 0.30, 0), ("plastic", (0.010, 0.010, 0.011), 0.42, 0),
            ("fan", (0.016, 0.016, 0.018), 0.46, 0), ("pit", (0.001, 0.001, 0.001), 0.9, 0), ("housing", (0.010, 0.010, 0.011), 0.38, 0.2),
            ("barrel", (0.013, 0.013, 0.014), 0.33, 0.4), ("chip", (0.013, 0.013, 0.014), 0.46, 0), ("marking", (0.50, 0.50, 0.49), 0.6, 0),
            ("dark_marking", (0.06, 0.065, 0.07), 0.6, 0), ("ceramic", (0.32, 0.20, 0.11), 0.42, 0), ("alumina", (0.78, 0.77, 0.74), 0.5, 0),
            ("resistor", (0.012, 0.012, 0.013), 0.28, 0), ("ferrite", (0.06, 0.06, 0.065), 0.55, 0), ("solder_dome", (0.80, 0.79, 0.76), 0.18, 1),
            ("window", (0.66, 0.70, 0.22), 0.12, 0), ("sensor", (0.05, 0.052, 0.06), 0.5, 0), ("phosphor", (0.92, 0.80, 0.02), 0.55, 0),
            ("strap", (0.018, 0.018, 0.02), 0.85, 0), ("capacitor", (0.03, 0.04, 0.10), 0.32, 0), ("xt", (0.86, 0.52, 0.02), 0.42, 0),
            ("bar_front", (0.70, 0.72, 0.74), 0.42, 0), ("bar_back", (0.55, 0.02, 0.015), 0.42, 0), ("yellow", (0.75, 0.55, 0.02), 0.45, 0),
            ("usb", (0.02, 0.10, 0.45), 0.45, 0)):
        material(name, colour, rough, metal)
    material("lens", (0.010, 0.008, 0.022), 0.03, Coat_Weight=1.0, Coat_Roughness=0.0)
    material("optic", (0.97, 0.98, 0.98), 0.03, Transmission_Weight=1.0, IOR=1.585)
    material("optic_frosted", (0.95, 0.96, 0.97), 0.38, Transmission_Weight=1.0, IOR=1.585)
    for name, colour in (("red", (0.55, 0.012, 0.010)), ("black", (0.012, 0.012, 0.012)), ("white", (0.72, 0.71, 0.68)), ("yellow", (0.72, 0.50, 0.02)),
                         ("orange", (0.75, 0.20, 0.01)), ("green", (0.02, 0.28, 0.05)), ("purple", (0.20, 0.03, 0.34)), ("blue", (0.015, 0.05, 0.45)),
                         ("gray", (0.25, 0.25, 0.26))):
        material(f"wire_{name}", colour, 0.38)


# ---- small things ------------------------------------------------------------ #
def at(x, y, z):
    return Matrix.Translation((x, y, z))


def screw(part, x, y, z, down=False, mat="screw", size=1.0):
    """An M3 button head with its hexagonal hole, on a surface at z."""
    move = at(x, y, z) @ (UNDER if down else Matrix.Identity(4))
    r = 2.75 * size
    part.lathe(mat, [(r, 0), (r * 0.96, 0.55 * size), (r * 0.7, 1.35 * size), (1.15 * size, 1.6 * size)], move, 14)
    part.lathe("pit", [(1.15 * size, 1.6 * size), (1.1 * size, 0.6 * size), (0, 0.6 * size)], move, 6)


def post(part, x, y, z0, z1, mat="post", wide=2.9):
    part.lathe(mat, [(0, z0), (wide - 0.3, z0), (wide, z0 + 0.3), (wide, z1 - 0.3), (wide - 0.3, z1), (0, z1)], at(x, y, 0), 6)


def wire(part, colour, points, radius, steps=5, round_=2):
    part.tube(colour if colour in MATS else f"wire_{colour}", points, radius, steps, round_)


def tie(part, middle, size, turn=0.0, wide=2.4, mat="plastic", upright=False):
    """A cable tie around something of this size (across, high), whose length runs along x before the turn,
    or upright."""
    x, y, z = middle
    across, high = size[0] / 2 + 0.5, size[1] / 2 + 0.5
    move = at(x, y, z) @ Matrix.Rotation(math.radians(turn), 4, "Z") @ Matrix.Rotation(math.pi / 2 * upright, 4, "Y")
    for side in (-1, 1):
        part.box(mat, (0, side * across, 0), (wide, 0.9, high * 2 + 0.9), bevel=0.2, move=move, steps=1)
        part.box(mat, (0, 0, side * high), (wide, across * 2 + 0.9, 0.9), bevel=0.2, move=move, steps=1)
    part.box(mat, (0, across * 0.55, high + 0.9), (4.2, 4.4, 2.4), bevel=0.4, move=move)


def socket(part, middle, size, way, mat="tin", inside="plastic", tongue=None):
    """A socket in a metal shell: a box open towards ``way`` (1 or -1 along y)."""
    (x, y, z), (wide, deep, high) = middle, size
    t = 0.45
    for s in (-1, 1):
        part.box(mat, (x + s * (wide - t) / 2, y, z), (t, deep, high), bevel=0.0)
        part.box(mat, (x, y, z + s * (high - t) / 2), (wide, deep, t), bevel=0.0)
    part.box("pit", (x, y - way * (deep / 2 - 0.8), z), (wide - t, 1.0, high - t), bevel=0.0)
    if tongue:
        part.box(tongue, (x, y + way * 0.4, z + high * 0.12), (wide * 0.8, deep - 2.4, high * 0.28), bevel=0.0)
    elif inside:
        part.box(inside, (x, y - way * 1.2, z - high * 0.28), (wide * 0.8, deep - 3.0, high * 0.2), bevel=0.0)


# ---- the frame --------------------------------------------------------------- #
LOOPS = json.loads((FRAME / "outlines.json").read_text())


def carbon(name, loops, move, thick, parent):
    """A plate with these outlines, the outer one first; round holes for screws get fewer corners."""
    clean = []
    for loop in loops:
        xs, ys = zip(*loop)
        wide = max(xs) - min(xs)
        if wide < 3.6:
            x, y = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
            loop = [(x + wide / 2 * math.cos(a), y + wide / 2 * math.sin(a)) for a in (2 * math.pi * k / 14 for k in range(14))]
        clean.append(loop)
    bm = flat(clean[0], clean[1:])
    top = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
    bmesh.ops.translate(bm, vec=(0, 0, thick), verts=[v for v in top["geom"] if isinstance(v, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    uv = bm.loops.layers.uv.verify()
    for face in bm.faces:
        face.material_index = 0 if abs(face.normal.z) > 0.5 else 1
        for loop in face.loops:                 # the cloth lies along the arms
            x, y = loop.vert.co.x, loop.vert.co.y
            loop[uv].uv = (x + y) / 11.314, (x - y) / 11.314
    bm.transform(move)
    bm.transform(Matrix.Scale(S, 4))
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for mat in ("drone_carbon", "edge"):
        mesh.materials.append(MATS[mat])
    thing = bpy.data.objects.new(name, mesh)
    parent.users_collection[0].objects.link(thing)
    thing.parent = parent


def build_frame(root):
    carbon("Main plate", LOOPS["main"], at(0, 0, MAIN[0]), 5, root)         # first: craft.cpp finds the drone by it
    carbon("Top plate", LOOPS["top"], at(0, 0, TOP[0]), 3, root)
    carbon("Battery plate", LOOPS["battery"], at(0, 0, BELOW[0]), 2, root)
    for side in (1, -1):                    # upright, across the drone, their holes 5 mm under the plate
        stand = Matrix(((0, 0, side, side * 47.5), (side, 0, 0, 0), (0, 1, 0, -36.0), (0, 0, 0, 1)))
        carbon("Front legs" if side > 0 else "Back legs", LOOPS["leg"], stand, 4, root)

    holder = Part("Battery holder")
    bpy.ops.wm.stl_import(filepath=str(FRAME / "battery_holder.stl"))
    thing = bpy.context.selected_objects[0]
    bm = bmesh.new()
    bm.from_mesh(thing.data)
    bpy.data.objects.remove(thing)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.01)
    bmesh.ops.dissolve_limit(bm, angle_limit=math.radians(7), verts=bm.verts, edges=bm.edges)
    bmesh.ops.triangulate(bm, faces=bm.faces)
    holder.take(bm, "print", at(-47.5, 28, BELOW[0]) @ UNDER)
    holder.finish(root, angle=30)

    part = Part("Posts and screws")
    for sx in (-1, 1):
        for sy in (-1, 1):
            post(part, sx * 57.5, sy * 57.5, MAIN[1], TOP[0])
            post(part, sx * 40.5, sy * 22.5, BELOW[1], MAIN[0])
            post(part, sx * 47.5, sy * 45.2, MAIN[1], 16, "brass", 2.6)
            screw(part, sx * 57.5, sy * 57.5, TOP[1])
            screw(part, sx * 57.5, sy * 57.5, MAIN[0], True)
            screw(part, sx * 40.5, sy * 22.5, MAIN[1])
            screw(part, sx * 40.5, sy * 22.5, -36.0, True, size=0.9)
            screw(part, sx * 47.5, sy * 45.2, MAIN[0], True)
            screw(part, sx * 47.5, sy * 45.2, 17.6)
        for y in (-8.5, 8.5):               # through the legs into the holder
            move = at(sx * 51.5, y, -37) @ Matrix.Rotation(sx * math.pi / 2, 4, "Y")
            part.lathe("steel", [(2.75, 0), (2.6, 0.6), (1.9, 1.35), (1.15, 1.6)], move, 14)
            part.lathe("pit", [(1.15, 1.6), (1.1, 0.6), (0, 0.6)], move, 6)
    part.finish(root)


# ---- motors and propellers ----------------------------------------------------- #
def build_motors(root):
    part = Part("Motors")
    for x, y, _ in ROTORS:
        move = at(x, y, 0) @ UNDER          # z points down from here: they hang under the arms
        part.lathe("nickel", [(4.6, 0), (13.6, 0), (14.0, 0.4), (14.0, 2.2), (13.2, 3.0), (9.0, 3.4), (4.6, 3.6), (4.6, 0)], move, 48)
        part.lathe("steel", [(9.6, 3.2), (9.6, 5.8), (4.0, 5.8)], move, 32)
        for k in range(12):                 # the coils, seen between the base and the turning can
            a = 2 * math.pi * k / 12
            part.box("coil", (12.4, 0, 4.7), (6.0, 4.4, 2.4), bevel=0.9, move=move @ Matrix.Rotation(a, 4, "Z"))
            part.box("coil", (9.6, 0, 16.4), (7.0, 3.6, 2.2), bevel=0.9, move=move @ Matrix.Rotation(a, 4, "Z"), steps=1)
        part.lathe("nickel", [(15.2, 5.4), (16.5, 5.2), (16.7, 5.5), (16.7, 9.4)], move, 64)
        part.lathe("band", [(16.7, 9.4), (16.72, 9.5), (16.72, 10.6), (16.7, 10.7)], move, 64)
        part.lathe("nickel", [(16.7, 10.7), (16.7, 16.9), (16.3, 18.0), (15.2, 18.9), (13.4, 19.3), (13.4, 18.2), (15.0, 17.4), (15.2, 5.4)], move, 64)
        for k in range(7):                  # its spokes
            part.box("nickel", (9.6, 0, 18.7), (9.6, 3.0, 1.5), bevel=0.35, move=move @ Matrix.Rotation(2 * math.pi * k / 7, 4, "Z"))
        part.lathe("nickel", [(0, 17.6), (5.8, 17.6), (6.0, 19.4), (5.7, 20.3), (3.2, 20.6), (0, 20.6)], move, 40)
        part.lathe("steel", [(2.0, 20.6), (2.0, 34.4), (1.7, 34.7), (0, 34.7)], move, 20)
        for dx, dy in ((9.5, 0), (-9.5, 0), (0, 9.5), (0, -9.5)):
            screw(part, x + dx, y + dy, MAIN[1])
    part.finish(root)


def build_propellers(root):
    """HQProp 7x4x3: three blades, 177.8 mm across, 101.6 mm of pitch, light grey."""
    for index, (x, y, spin) in enumerate(ROTORS):
        part = Part(f"Propeller {index + 1}")
        for blade in range(3):
            bm, grid, rows, across = bmesh.new(), [], 34, 11
            for i in range(rows + 1):
                t = 1 - (1 - i / rows) ** 1.7
                r = 5.5 + t * 83.4
                chord = 10.5 + 9.5 * math.sin(math.pi * min(1.0, (t * 1.9) ** 0.8) / 2) - 9.0 * max(0.0, t - 0.4) / 0.6
                end = max(0.0, (t - 0.9) / 0.1)
                chord *= math.sqrt(max(0.0, 1 - end ** 2.4)) * 0.995 + 0.005
                twist = min(math.atan(101.6 / (2 * math.pi * r)), math.radians(40))
                thick = 3.0 - 2.1 * t ** 0.6
                bend = 3.0 * math.sin(math.pi * t)
                row = []
                for skin in (1, -1):
                    for j in range(across + 1):
                        s = (1 - math.cos(math.pi * j / across)) / 2
                        if skin < 0:
                            s = 1 - s
                            if j in (0, across):
                                continue
                        body = 2.6 * (0.2969 * math.sqrt(s) - 0.126 * s - 0.3516 * s ** 2 + 0.2843 * s ** 3 - 0.1036 * s ** 4)
                        a = (0.42 - s) * chord + bend
                        b = 0.06 * chord * 4 * s * (1 - s) + skin * body * thick
                        row.append(bm.verts.new((r, spin * (a * math.cos(twist) - b * math.sin(twist)), a * math.sin(twist) + b * math.cos(twist))))
                grid.append(row)
            for low, high in zip(grid, grid[1:]):
                for k in range(len(low)):
                    n = (k + 1) % len(low)
                    bm.faces.new((low[k], low[n], high[n], high[k]))
            bm.faces.new(grid[0])
            bm.faces.new(grid[-1])
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
            part.take(bm, "propeller", Matrix.Rotation(2 * math.pi * blade / 3, 4, "Z"))
        part.lathe("propeller", [(2.5, 3.4), (6.2, 3.4), (6.75, 2.8), (6.75, -2.8), (6.2, -3.4), (2.5, -3.4)], Matrix.Identity(4), 40)
        part.lathe("nut", [(2.0, -3.4), (4.6, -3.4), (4.6, -3.9), (2.0, -3.9)], Matrix.Identity(4), 28)
        part.lathe("nut", [(4.0, -3.9), (4.0, -7.2), (3.5, -7.7), (2.0, -7.7)], Matrix.Identity(4), 6)
        thing = part.finish(root, angle=45)
        thing.location = Vector((x, y, PROP)) * S
        thing.rotation_euler.z = math.radians((17, 71, 38, 95)[index])


# ---- the electronics between the plates ------------------------------------------ #
def build_controllers(root):
    """The motor controller and under it the flight controller, faces down on four long screws."""
    esc = Board("esc", (47, 36), seed=21, fine=22)
    esc.traces(120)
    for sy in (-1, 1):
        for k in range(6):
            esc.rect("tin", -17.5 + 7 * k, sy * 16.2, 4.6, 3.0, r=0.4)
        esc.keep(0, sy * 16, 44, 4.4)
    for y in (-5.5, 5.5):
        esc.rect("tin", -20.4, y, 5.0, 7.0, r=0.5)
        esc.keep(-20.4, y, 6, 8)
    for x in (-10, 10):
        for y in (-10, 10):
            esc.ring(x, y, 2.6, 1.6)
            esc.keep(x, y, 6.4, 6.4)
    fets = [(-16 + 6.4 * i, sy * (12.0 - 5.6 * j)) for i in range(6) for j in range(2) for sy in (-1, 1)
            if min(abs(abs(-16 + 6.4 * i) - 10), 9) > 3.4 or abs(12.0 - 5.6 * j - 10) > 4.8]
    for x, y in fets:
        esc.keep(x, y, 5.6, 5.2)
    for x in (-6.4, 0, 6.4):
        esc.chip(x, 0, 4, 4, 5)
    esc.scatter(26)
    esc.save()
    board_material("esc")
    plate("Motor controller", flat(rounded([(23.5, 18), (-23.5, 18), (-23.5, -18), (23.5, -18)], 2)), esc, -8.6, -7.0, root, faces_down=True)
    part = Part("Motor controller parts")
    solder_on(part, esc, -8.6, True)
    over = at(0, 0, -8.6) @ UNDER
    for x, y in fets:
        part.box("chip", (x, y, 0.5), (5.0, 4.6, 1.0), bevel=0.12, move=over, steps=1)
        part.box("tin", (x, y + 2.35, 0.2), (4.2, 0.6, 0.3), bevel=0.0, move=over)
    for x in (-6.4, 0, 6.4):
        part.box("chip", (x, 0, 0.45), (4, 4, 0.8), bevel=0.08, move=over, steps=1)
    for sy in (-1, 1):
        for k in range(6):
            part.box("solder_dome", (-17.5 + 7 * k, sy * 16.0, 0.5), (3.4, 2.4, 1.0), bevel=0.4, move=over)
    part.box("alumina", (20.6, 0, 1.4), (4.2, 11.0, 2.8), bevel=0.2, move=over)     # the plug to the flight controller

    fc = Board("fc", (32, 27), seed=5, fine=30, back="#0a0a0c", trace="#121418")
    fc.traces(90)
    for x in (-10, 10):
        for y in (-10, 10):
            fc.ring(x, y, 2.3, 1.6)
            fc.keep(x, y, 5.4, 5.4)
    fc.chip(0, 0, 10, 10, 18)
    fc.chip(10.5, 1.5, 4.5, 3, 4)
    fc.chip(-10.5, 1.5, 4.5, 3, 4)
    for k in range(9):
        fc.rect("pad", -12 + 3 * k, 12.4, 1.6, 1.2)
    fc.keep(0, 12.4, 30, 2.4)
    fc.text(0, 7.6, "H743", 1.7)
    fc.keep(0, 7.6, 8, 2.4)
    fc.scatter(40)
    fc.save()
    board_material("fc")
    plate("Flight controller", flat(rounded([(16, 13.5), (-16, 13.5), (-16, -13.5), (16, -13.5)], 2)), fc, -17.4, -15.8, root, faces_down=True)
    solder_on(part, fc, -17.4, True)
    over = at(0, 0, -17.4) @ UNDER
    part.box("chip", (0, 0, 0.7), (10, 10, 1.4), bevel=0.12, move=over)
    for x in (-10.5, 10.5):
        part.box("alloy", (x, 1.5, 0.5), (4.5, 3.0, 0.95), bevel=0.1, move=over)
    part.box("tin", (0, 11.6, 1.6), (9.0, 7.3, 3.2), bevel=1.2, move=over, steps=4)      # USB-C, on its right side
    part.box("pit", (0, 15.27, 1.6), (6.6, 0.1, 1.2), bevel=0.0, move=over)
    part.box("tin", (0, -10.2, 0.8), (11.5, 6.5, 1.5), bevel=0.15, move=over)            # the memory card
    for x in (-13.6, 13.6):
        part.box("alumina", (x, -1.6, 1.4), (4.0, 8.0, 2.8), bevel=0.2, move=over)
    for x in (-10, 10):
        for y in (-10, 10):
            post(part, x, y, -7.0, 0, "plastic", 2.4)
            post(part, x, y, -15.8, -8.6, "plastic", 2.4)
            screw(part, x, y, -17.4, True, "steel", 0.8)
    part.finish(root)


def build_power(root):
    """Battery, its plug, the capacitor and the 12 V module."""
    x, y, z = BATTERY
    part = Part("Battery")
    part.box("foil_plain", (x, y, z), (139.4, 43.4, 32.4), bevel=3.2, steps=4)
    for end in (-1, 1):
        part.box("plastic", (x + end * 69.6, y, z), (0.8, 38, 27), bevel=0.35)
    part.lathe("alumina", [(5.2, 0), (5.2, 0.25), (0, 0.25)], at(x + 70, y, z) @ Matrix.Rotation(math.pi / 2, 4, "Y"), 32)
    part.finish(root)
    wrap = Part("Battery sleeve")
    for side in (-1, 1):
        bm = bmesh.new()
        corners = [bm.verts.new((x + sx * 66.0, y + side * 21.78, z + sz * 13.2)) for sx, sz in ((side, -1), (-side, -1), (-side, 1), (side, 1))]
        face = bm.faces.new(corners)
        uv = bm.loops.layers.uv.new("UVMap")
        for loop, spot in zip(face.loops, ((0, 0), (1, 0), (1, 1), (0, 1))):
            loop[uv].uv = spot
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        if face.normal.y * side < 0:
            face.normal_flip()
        wrap.take(bm, "foil")
    wrap.finish(root)

    part = Part("Power")
    for sx in (-33.0, 27.0):                # two straps, through the holder and around the battery
        part.box("strap", (sx, 0, -82.7), (16, 45.4, 1.3), bevel=0.3)
        for side in (-1, 1):
            part.box("strap", (sx, side * 22.4, -64.6), (16, 1.3, 37.2), bevel=0.3)
        part.box("strap", (sx, 0, -46.4), (16, 45.4, 1.3), bevel=0.3)
        part.box("strap", (sx + 1, 23.3, -63), (15, 1.0, 22), bevel=0.3)
    # The plug pair, battery's half and the drone's, over the back of the battery.
    part.box("xt", (-83.5, 0, -27.0), (16, 16.0, 8.2), bevel=1.2, steps=3)
    part.box("xt", (-69.0, 0, -27.0), (13.5, 14.6, 7.0), bevel=0.8, steps=3)
    for s, colour in ((-1, "black"), (1, "red")):
        wire(part, colour, [(-97, s * 9, -57), (-103.5, s * 8.4, -53), (-107, s * 6.4, -41), (-102, s * 4.4, -29.5), (-91, s * 3.6, -27)], 1.9, 7, 5)
        wire(part, colour, [(-62.6, s * 3.6, -27), (-54, s * 4.0, -25.5), (-44, s * 5.0, -19.5), (-34, s * 5.4, -13.6), (-22, s * 5.5, -9.6)], 1.9, 7, 5)
        part.box("solder_dome", (-21.4, s * 5.5, -9.6), (5.2, 4.8, 1.8), bevel=0.7)
        part.tube("plastic", [(-65.0, s * 3.6, -27), (-58.6, s * 3.7, -26.4)], 2.4, 3, 2)
        wire(part, colour, [(-23, s * 8.2, -9.6), (-29, s * 10, -10.8), (-36, s * 10.5, -9.2)], 1.0)      # to the 12 V module
    # The cells' balance plug, tied along the side.
    for k, colour in enumerate(("black", "white", "white", "white", "white", "white", "red")):
        wire(part, colour, [(-97, 14 + 0.9 * k - 3, -72), (-104, 15 + 0.9 * k - 3, -71), (-103, 20 + 0.5 * k, -66 + 0.7 * k), (-96, 23.6, -69 + 1.25 * k), (-86, 23.6, -69 + 1.25 * k)], 0.55, 4, 1)
    part.box("alumina", (-81.5, 23.9, -65.2), (9.5, 3.4, 11.5), bevel=0.4)
    tie(part, (-60, 0, -27), (9.6, 4.6))

    part.box("alloy", (-44, 0, -6.4), (24, 35, 8.6), bevel=0.8)             # the 12 V module: a case with ribs
    for k in range(9):
        part.box("alloy", (-44, -14 + 3.5 * k, -11.2), (22.5, 1.1, 1.6), bevel=0.25, steps=1)
    part.box("plastic", (-44, 0, -1.2), (24.6, 35.6, 2.2), bevel=0.3)
    turn = Matrix.Rotation(math.pi / 2, 4, "X")
    part.lathe("capacitor", [(0, -10), (4.6, -10), (5.0, -9.4), (5.0, 9.2), (4.7, 9.8)], at(31.8, 0, -8.6) @ turn, 32)
    part.lathe("alloy", [(4.7, 9.8), (4.2, 9.9), (0, 9.7)], at(31.8, 0, -8.6) @ turn, 32)
    for s, colour in ((-1, "black"), (1, "red")):
        wire(part, colour, [(31.8 + s, 10, -8.6), (30 + s, 13.5, -9.4), (25, 14 + s, -10), (21.5, 13 + s * 1.2, -9.4)], 0.55)
    part.finish(root)


def build_computer(root):
    """Intel's NUC 12 Pro as a bare board: its cooler on top, its sockets and memory below."""
    z0, z1 = 16.0, 17.6
    outline = rounded([(50.8, 52.05), (-50.8, 52.05), (-50.8, -52.05), (50.8, -52.05)], 2.4)
    holes = [[(sx * 47.5 + 1.7 * math.cos(a), sy * 45.2 + 1.7 * math.sin(a)) for a in (2 * math.pi * k / 14 for k in range(14))]
             for sx in (-1, 1) for sy in (-1, 1)]
    board = Board("nuc", (101.6, 104.1), seed=12, fine=11, back="#0b1f17", trace="#123224")
    board.traces(560)
    for sx in (-1, 1):
        for sy in (-1, 1):
            board.ring(sx * 47.5, sy * 45.2, 3.4, 1.7)
            board.keep(sx * 47.5, sy * 45.2, 8, 8)
    board.keep(0, -4, 84, 92)
    for k in range(7):
        board.rect("tin", -45.6, -30 + 5 * k, 3.0, 3.0, r=0.3)
        board.keep(-45.6, -30 + 5 * k, 4, 4)
    board.scatter(120)
    board.save()
    board_material("nuc")
    plate("Computer board", flat(outline, holes), board, z0, z1, root)
    part = Part("Computer parts")
    solder_on(part, board, z1)
    for k in range(4):                      # its coils and capacitors by the edge
        part.box("ferrite", (45.6, -30 + 8 * k, z1 + 1.6), (6, 6, 3.2), bevel=0.4)
    for k in range(5):
        part.lathe("alloy", [(0, 0), (2.0, 0), (2.0, 4.4), (1.7, 4.7), (0, 4.7)], at(-45.4, 8 + 4.6 * k, z1), 18)

    # The cooler: fins at the back, a flat grey housing, the fan in it.
    high = z1 + 15.46
    for k in range(44):
        part.box("copper" if k % 11 == 5 else "alloy", (-38.7 + 1.8 * k, -44.0, z1 + 8.2), (0.45, 17, 13.6), bevel=0.0)
    for z in (z1 + 1.1, high - 0.4):
        part.box("alloy", (0, -44.0, z), (80, 17, 0.6), bevel=0.1)
    part.box("copper", (0, -33.2, z1 + 3.4), (76, 7.0, 3.0), bevel=1.2)
    part.box("copper", (0, -25.6, z1 + 3.4), (70, 7.0, 3.0), bevel=1.2)
    middle, reach = (0.0, 2.0), 27.5
    round_ = [(middle[0] + reach * math.cos(a), middle[1] + reach * math.sin(a)) for a in (2 * math.pi * k / 48 for k in range(48))]
    shape = [(40, -36)] + [(39.0 * math.cos(a) + 1.0, 3 + 39 * math.sin(a)) for a in (math.radians(d) for d in range(-10, 191, 8))] + [(-40, -36)]
    for z, thick, hole in ((high - 0.9, 0.9, round_), (z1 + 1.2, 0.8, None)):
        bm = flat(shape, [hole] if hole else [])
        top = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
        bmesh.ops.translate(bm, vec=(0, 0, thick), verts=[v for v in top["geom"] if isinstance(v, bmesh.types.BMVert)])
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        part.take(bm, "alloy" if hole else "fan", at(0, 0, z))
    bm = bmesh.new()                        # and its wall
    lows, highs = ([bm.verts.new((px, py, z)) for px, py in shape] for z in (z1 + 1.6, high - 0.4))
    for k in range(len(shape) - 1):
        bm.faces.new((lows[k], lows[k + 1], highs[k + 1], highs[k]))
    part.take(bm, "fan")
    bm = bmesh.new()
    lows, highs = ([bm.verts.new((px, py, z)) for px, py in shape[::-1]] for z in (z1 + 1.6, high - 0.4))
    for k in range(len(shape) - 1):
        bm.faces.new((lows[k], lows[k + 1], highs[k + 1], highs[k]))
    part.take(bm, "fan", at(0, 0.0, 0) @ Matrix.Diagonal((0.985, 0.985, 1, 1)))
    hub = at(middle[0], middle[1], 0)
    part.lathe("fan", [(13.0, z1 + 2.2), (13.0, high - 2.0), (12.2, high - 1.4), (0, high - 1.3)], hub, 40)
    part.lathe("alumina", [(8.5, high - 1.3), (8.5, high - 1.2), (0, high - 1.2)], hub, 32)
    for k in range(31):
        blade = []
        for j in range(5):
            r = 13.0 + 3.2 * j
            a = 2 * math.pi * k / 31 + 0.055 * j * j * 0.5
            blade.append((r * math.cos(a), r * math.sin(a)))
        for (xa, ya), (xb, yb) in zip(blade, blade[1:]):
            turn = math.degrees(math.atan2(yb - ya, xb - xa))
            part.box("fan", ((xa + xb) / 2, (ya + yb) / 2, z1 + 7.4), (math.hypot(xb - xa, yb - ya) + 0.2, 0.6, 9.6), turn, 0.0, hub)
    for k, colour in enumerate(("red", "black", "yellow", "blue")):
        wire(part, colour, [(28, 14 + k, high + 0.4), (36, 20 + k, high - 0.6), (43, 27 + k, z1 + 8), (44.4, 31 + 1.2 * k, z1 + 3.2)], 0.5)
    part.box("alumina", (45.4, 32.8, z1 + 1.8), (4.4, 7.4, 3.4), bevel=0.2)
    part.box("chip", (-45.0, 20.4 - 40, z1 + 3.2), (8.6, 8.2, 6.4), bevel=0.3)              # the 12 V socket, to the back of the drone
    part.box("plastic", (-52.4, -19.6, z1 + 3.2), (8.0, 7.4, 5.6), bevel=0.4)
    part.box("alumina", (24, 20, high + 0.05), (12, 7, 0.1), 28, 0.0)

    # Below: the back panel to the right, the front panel to the left.
    for x, wide, tall, kind in ((41.0, 9.4, 9.6, "jack"), (26.0, 15.2, 6.0, "hdmi"), (7.0, 16.2, 9.4, "lan"), (-12.0, 13.4, 10.05, "usb"), (-36.6, 15.2, 6.0, "hdmi")):
        if kind == "jack":
            part.box("chip", (x, -45.2, z0 - tall / 2), (wide, 14, tall), bevel=0.3)
            part.lathe("pit", [(3.2, 0), (3.2, 0.12), (0, 0.12)], at(x, -52.2, z0 - tall / 2) @ Matrix.Rotation(math.pi / 2, 4, "X"), 24)
        else:
            socket(part, (x, -45.6, z0 - tall / 2), (wide, 14 if kind != "lan" else 20, tall), -1, tongue="usb" if kind == "usb" else None)
    for x in (-1, 13):
        socket(part, (x, 45.8, z0 - 3.6), (13.2, 13, 6.6), 1, tongue="plastic")
    part.lathe("pit", [(1.9, 0), (1.9, 0.12), (0, 0.12)], at(27, 52.0, z0 - 3.2) @ Matrix.Rotation(-math.pi / 2, 4, "X"), 20)
    part.box("chip", (27, 46.4, z0 - 3.2), (7, 11, 6), bevel=0.3)
    part.box("alloy", (38, 50.8, z0 - 2.4), (6.4, 3.4, 3.6), bevel=0.4)
    for k in range(2):                      # two memory sticks and the disk
        part.box("nuc_dark" if "nuc_dark" in MATS else "chip", (-34 + 13 * k, 0, z0 - 6.4 + 2.6 * k), (30, 69.6, 1.2), bevel=0.0)
        for j in range(4):
            part.box("chip", (-34 + 13 * k, -26 + 17.3 * j, z0 - 7.5 + 2.6 * k), (11, 12, 1.0), bevel=0.1, steps=1)
    part.box("chip", (18, 4, z0 - 3.6), (22, 80 - 14, 1.0), bevel=0.0)
    part.box("chip", (18, -10, z0 - 4.6), (15, 18, 1.2), bevel=0.1)
    part.finish(root)


# ---- what it sees with --------------------------------------------------------- #
def capsule(length, wide, deep, move):
    """A slot's shape for cutting: standing, round at both ends."""
    bm = bmesh.new()
    pts = [(wide / 2 * math.cos(a), length / 2 - wide / 2 + wide / 2 * math.sin(a)) for a in (math.pi * k / 8 for k in range(9))]
    pts += [(-x, -y) for x, y in pts]
    low, high = ([bm.verts.new((d, x, y)) for x, y in pts] for d in (-deep / 2, deep / 2))
    bm.faces.new(low[::-1])
    bm.faces.new(high)
    for k in range(len(pts)):
        n = (k + 1) % len(pts)
        bm.faces.new((low[k], low[n], high[n], high[k]))
    bm.transform(move)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    return bm


def build_scanner(root):
    """The Livox Mid-360, modelled after its CAD file. Measured from the top plate."""
    base = TOP[1]
    part = Part("Scanner base")
    part.box("shell", (0, 0, base + 2.35), (64.8, 64.8, 4.7), bevel=1.0, steps=3)
    part.finish(root)

    body = Part("Scanner body")
    bm = bmesh.new()
    rings = []
    for z, half, corner in ((4.9, 32.2, 5.0), (8.0, 32.1, 5.2), (23.0, 31.2, 5.6), (25.6, 30.6, 6.4), (27.2, 29.0, 7.6), (28.2, 26.6, 9.5)):
        ring = []
        for q in range(4):
            for k in range(7):
                a = math.pi / 2 * (q + k / 6)
                cx, cy = ((1, 1), (-1, 1), (-1, -1), (1, -1))[q]
                ring.append(bm.verts.new((cx * (half - corner) + corner * math.cos(a), cy * (half - corner) + corner * math.sin(a), z)))
        rings.append(ring)
    for z, r in ((29.4, 26.8), (31.0, 25.4), (33.6, 25.2)):      # the neck
        rings.append([bm.verts.new((r * math.cos(a), r * math.sin(a), z)) for a in (math.pi / 2 * (q + k / 6 * 0.98 + 0.01) for q in range(4) for k in range(7))])
    for low, high in zip(rings, rings[1:]):
        for k in range(len(low)):
            n = (k + 1) % len(low)
            bm.faces.new((low[k], low[n], high[n], high[k]))
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    body.take(bm, "shell", at(0, 0, base))
    thing = body.finish(root, angle=32)
    cuts = Part("cuts")
    for side in (-1, 1):                    # cooling slots, deeper towards the top
        for k in range(9):
            x = -26.4 + 6.6 * k
            for deep, lean, z, long in ((7.0, 0, 16.5, 22.0), (15.0, 22, 25.6, 13.0)):
                cuts.take(capsule(long, 4.0, deep, at(x, side * (32.4 if not lean else 31.0), base + z) @ Matrix.Rotation(side * math.pi / 2, 4, "Z")
                                  @ Matrix.Rotation(math.radians(-lean), 4, "Y")), "shell")
    knife = cuts.finish(root)
    cut = thing.modifiers.new("Slots", "BOOLEAN")
    cut.operation, cut.object, cut.solver, cut.use_self = "DIFFERENCE", knife, "EXACT", True
    bpy.context.view_layer.update()
    made = bpy.data.meshes.new_from_object(thing.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    thing.modifiers.clear()
    thing.data = made
    made.set_sharp_from_angle(angle=math.radians(32))
    bpy.data.objects.remove(knife)

    part = Part("Scanner head")
    ring = [(25.2, 33.6), (25.5, 34.2), (25.5, 39.2), (24.9, 39.9), (22.6, 40.0), (22.2, 39.2)]
    part.lathe("ring", [(r, z + base) for r, z in ring], Matrix.Identity(4), 72)
    for k in range(48):
        a = 2 * math.pi * k / 48
        part.box("ring", (25.45, 0, base + 36.7), (0.8, 2.0, 4.6), bevel=0.2, move=Matrix.Rotation(a, 4, "Z"), steps=1)
    dome = [(21.8 * math.cos(a), 39.5 + 21.8 * math.sin(a)) for a in (math.radians(d) for d in range(0, 71, 5))]
    part.lathe("dome", [(r, z + base) for r, z in dome] + [(7.0, base + 60.1), (0, base + 60.1)], Matrix.Identity(4), 72)
    # Its socket at the back, and the cable's plug on it.
    back = at(-32.0, 0, base + 14.7) @ Matrix.Rotation(-math.pi / 2, 4, "Y")
    part.box("shell", (0, 0, 0.6), (16.4, 22.0, 1.2), bevel=0.4, move=back)
    for sx in (-6.4, 6.4):
        for sy in (-9.0, 9.0):
            part.lathe("steel", [(1.4, 1.2), (1.2, 1.9), (0, 2.0)], back @ at(sx, sy, 0), 14)
    part.lathe("brass", [(5.9, 1.2), (5.9, 7.0)], back, 32)
    part.lathe("ring", [(6.0, 4.4), (7.4, 4.4), (7.4, 14.0), (6.6, 15.0), (6.0, 15.0)], back, 24)
    for k in range(16):
        part.box("ring", (7.4, 0, 9.0), (0.7, 1.4, 8.4), bevel=0.15, move=back @ Matrix.Rotation(2 * math.pi * k / 16, 4, "Z"), steps=1)
    part.lathe("plastic", [(6.2, 14.8), (6.6, 15.4), (6.6, 26.0), (5.4, 29.0), (3.4, 32.0), (3.0, 36.0), (0, 36.0)], back, 28)
    for x in (-24, 24):                     # from below through the top plate
        for y in (-18, 18):
            screw(part, x, y, TOP[0], True)
    part.finish(root)
    label("MID-360", 4.0, (32.0, 0, base + 15.0), root, 90, "dark_marking", 90)


def build_camera(root):
    """The Hikrobot MV-CA013-21UC with its 6 mm lens, hanging from a bracket on the top plate's front edge."""
    x, y, z = CAMERA
    ear = [(55.5, 26), (64, 26), (74, 16), (86, 16), (97, 39), (122, 39), (126, 36), (126, 26), (111, 23), (111, -15.5), (74, -15.5), (64, -26), (55.5, -26)]
    outline = rounded(ear, 3)
    holes = [[(60.5 + 1.6 * math.cos(a), hy + 1.6 * math.sin(a)) for a in (2 * math.pi * k / 14 for k in range(14))] for hy in (-20, -10, 0, 10, 20)]
    carbon("Camera bracket", [outline, *holes, rounded([(70, 6), (78, 6), (78, -6), (70, -6)], 2)], at(0, 0, 42), 3, root)
    part = Part("Camera")
    part.box("housing", (x, y, z), (30, 29, 29), bevel=0.8, steps=3)
    for side in (-1, 1):                    # a flat plate with four screws on its sides
        part.box("housing", (x - 1, side * 14.6, z), (16, 0.5, 26), bevel=0.2, steps=1)
        for dx in (-11.5, 12):
            for dz in (-10, 10):
                screw(part, x + dx, side * 14.5, z + dz, mat="steel", size=0.0001) if False else part.lathe(
                    "steel", [(1.5, 0), (1.3, 0.5), (0, 0.6)], at(x + dx, side * 14.5, z + dz) @ Matrix.Rotation(-side * math.pi / 2, 4, "X"), 14)
    for sx, sy in ((60.5, -20), (60.5, 0), (60.5, 20), (84, -10), (84, 10), (105.5, -10), (105.5, 10)):
        screw(part, sx, sy, 48 if sx < 70 else 45)
    front = at(x + 15, y, z) @ Matrix.Rotation(math.pi / 2, 4, "Y")
    part.lathe("band", [(14.3, 0), (14.3, 3.4), (13.9, 3.8), (12.6, 3.8)], front, 56)
    # The lens: mount, a ribbed ring to focus, the wide front with its glass set back.
    part.lathe("barrel", [(12.6, 3.0), (12.6, 5.2), (15.8, 5.8), (16.6, 6.6), (16.6, 13.4), (16.2, 14.0), (16.2, 15.6), (18.8, 17.4), (19.5, 18.4),
                          (19.5, 31.6), (19.1, 32.53), (18.0, 32.53), (17.6, 31.0), (17.4, 27.6), (13.0, 25.4)], front, 64)
    for k in range(48):
        part.box("barrel", (16.7, 0, 10.0), (0.7, 1.1, 6.0), bevel=0.15, move=front @ Matrix.Rotation(2 * math.pi * k / 48, 4, "Z"), steps=1)
    part.lathe("marking", [(19.53, 19.4), (19.53, 19.8)], front, 64)
    part.lathe("lens", [(13.0, 25.4), (11.0, 27.0), (7.5, 28.6), (3.8, 29.5), (0, 29.8)], front, 48)
    for k in range(2):                      # its two clamping screws
        part.lathe("steel", [(1.1, 18.8), (1.1, 22.6), (0, 22.8)], front @ Matrix.Rotation(math.radians(60 + 120 * k), 4, "Z") @ at(0, 0, 25.0 if k else 21.6)
                   @ Matrix.Rotation(math.pi / 2, 4, "Y"), 14)
    # Its back: the USB plug held by two screws, and the round 6-pin plug.
    part.box("plastic", (x - 24.6, y + 1, z + 6.5), (19, 20.5, 7.5), bevel=1.2)
    for s in (-1, 1):
        part.lathe("steel", [(1.9, 0), (1.9, 4.0), (1.5, 4.4), (0, 4.4)], at(x - 34, y + 1 + s * 7.8, z + 6.5) @ Matrix.Rotation(-math.pi / 2, 4, "Y"), 14)
    part.lathe("ring", [(4.3, 0), (4.3, 9.0), (3.8, 10.0), (2.4, 11.0), (2.0, 15.0), (0, 15.0)], at(x - 15, y - 6, z - 6.5) @ Matrix.Rotation(-math.pi / 2, 4, "Y"), 24)
    part.finish(root)
    label("MV-CA013-21UC", 2.0, (x - 1, -14.9, z), root, 0, "marking", 90)


def build_lights(root):
    """Two lights of our own: one ahead beside the lens and as far ahead, so that the lens does not stand in its light, one down under the battery, next to the
    sensor that measures what is below."""
    outline = rounded([(7, 7), (-7, 7), (-7, -7), (7, -7)], 1)
    lamp = Board("lamp", (14, 14), seed=3)
    lamp.traces(30)
    lamp.rect("tin", 0, 0, 3.4, 3.4)
    lamp.keep(0, 0, 4.2, 4.2)
    for px in (-3, 3):
        lamp.rect("tin", px, -5, 2.0, 1.8, r=0.5)
    lamp.keep(0, -5, 9, 2.6)
    lamp.scatter(8)
    lamp.save()
    board_material("lamp")
    stand = Matrix(((0, 0, 1, 127.0), (1, 0, 0, 32.0), (0, 1, 0, 34.0), (0, 0, 0, 1)))
    place = Matrix.Translation(stand.translation * S) @ stand.to_3x3().to_4x4()
    plate("Front light board", flat(outline), lamp, -1.2, 0, root).matrix_local = place
    small = Part("Front light small parts")
    solder_on(small, lamp, 0)
    small.finish(root).matrix_local = place
    part = Part("Front light")
    led(part, stand)
    part.box("print", (123.6, 32, 40.8), (8.0, 14, 2.4), bevel=0.4)         # its bracket, with cooling ribs
    part.box("alloy", (124.6, 32, 33.6), (2.4, 14, 13.4), bevel=0.3)
    for k in range(6):
        part.box("alloy", (121.4, 26.4 + 2.24 * k, 33.4), (4.2, 0.8, 11), bevel=0.0)
    screw(part, 120.0, 32, 45)
    for px, colour in ((-3, "black"), (3, "red")):
        wire(part, colour, [(127.6, 32 + px, 29.0), (127.6, 32 + px, 25.6), (121, 32 + px * 0.5, 24.6), (108, 29 + px * 0.3, 33), (94, 22 + px * 0.25, 39.6), (76, 19 + px * 0.25, 38.6), (62, 23 + px * 0.25, 24), (56, 25 + px * 0.25, 9), (46, 22 + px * 0.25, 6.0)], 0.6)
    part.finish(root)

    half = (17.0, 9.0)
    z1, z0 = -83.4, -84.6
    belly = Board("belly", (34, 18), seed=9)
    belly.traces(50)
    belly.rect("tin", 9, 0, 3.4, 3.4)
    belly.keep(9, 0, 12, 12)
    belly.keep(-8, 0, 8, 5)
    belly.text(-8, 6.2, "DOWN", 1.8)
    belly.keep(-8, 6.2, 9, 2.6)
    belly.scatter(16)
    belly.save()
    board_material("belly")
    plate("Belly board", flat(rounded([(half[0], half[1]), (-half[0], half[1]), (-half[0], -half[1]), (half[0], -half[1])], 1.5)), belly, z0, z1, root, faces_down=True)
    part = Part("Belly board parts")
    part.box("strap", (0, 0, -82.6), (32, 16, 1.6), bevel=0.2)              # soft tape to the battery
    solder_on(part, belly, z0, True)
    zones(part, at(-8, 0, z0) @ UNDER)
    over = at(9, 0, z0) @ UNDER
    led(part, over)
    for k, colour in enumerate(("red", "black", "yellow", "green")):
        wire(part, colour, [(15.5, -3 + 2 * k, z0 - 0.4), (19, -4 + 2 * k, z0 - 0.6), (18, 14 + k, -84.6), (15, 23.4, -80 + 0.8 * k), (13 + k, 23.4, -60), (12 + k, 21, -44),
                            (13 + k, 15, -31), (12 + k, 12, -20)], 0.5)
    part.finish(root)
    spot_lens(root, over)


# ---- small boards, bars and all the wires -------------------------------------------- #
def build_small(root):
    part = Part("Small boards")
    # The tray on the top plate's left side: the timing board and the USB serial board.
    part.box("print", (0, 45.8, 48.9), (84, 26, 1.8), bevel=0.5)
    for x in (-35, 35):
        part.lathe("print", [(4, 0), (4, 2.6), (0, 2.6)], at(x, 35.2, 47.9), 20)
        screw(part, x, 35, 49.8)
    stm = Board("stm", (53, 23), (12, 46), seed=33, fine=24, back="#0b2f6e", trace="#123c86")
    stm.traces(80)
    for y in (36.4, 55.6):
        stm.pin_row(y, 12 - 9.5 * 2.54, 20, 2.54)
        stm.keep(12, y, 52, 2.6)
    stm.chip(10, 46, 7, 7, 12)
    stm.text(24, 50.5, "STM32", 1.9)
    stm.keep(24, 50.5, 9, 2.6)
    stm.keep(36, 46, 6, 9)
    stm.keep(-11, 46, 6, 9)
    stm.scatter(18)
    stm.save()
    board_material("stm")
    plate("Timing board", flat(rounded([(38.5, 57.5), (-14.5, 57.5), (-14.5, 34.5), (38.5, 34.5)], 0.8)), stm, 53.0, 54.6, root)
    solder_on(part, stm, 54.6)
    part.box("chip", (10, 46, 55.4), (7, 7, 1.5), 45 * 0, 0.1)
    part.box("tin", (36.2, 46, 55.9), (5.6, 7.6, 2.6), bevel=0.3)
    part.box("tin", (22, 44.5, 56.2), (10.4, 4.2, 3.2), bevel=1.4, steps=4)     # its crystal
    part.box("alumina", (-3, 50.5, 55.6), (4, 3.4, 2.0), bevel=0.2)
    part.box("yellow", (-10.5, 43.6, 57.6), (2.4, 5.0, 6.0), bevel=0.2)
    part.box("yellow", (-10.5, 49.2, 57.6), (2.4, 5.0, 6.0), bevel=0.2)
    for y in (36.4, 55.6):
        part.box("plastic", (12, y, 51.8), (50.8, 2.4, 2.4), bevel=0.1, steps=1)
        for k in range(20):
            part.lathe("solder_dome", [(0.7, 0), (0.45, 0.5), (0.3, 1.3), (0, 1.35)], at(12 - 24.13 + 2.54 * k, y, 54.6), 10)
    usb = Board("serial", (22, 15), (-29, 46), seed=4, fine=30, back="#5c0d10", trace="#6e1418")
    usb.traces(26)
    usb.chip(-29, 46, 5, 5, 7)
    usb.keep(-39, 46, 4, 9)
    usb.scatter(9)
    usb.save()
    board_material("serial")
    plate("USB serial board", flat(rounded([(-18, 53.5), (-40, 53.5), (-40, 38.5), (-18, 38.5)], 0.8)), usb, 51.2, 52.8, root)
    solder_on(part, usb, 52.8)
    part.box("chip", (-29, 46, 53.4), (5, 5, 1.1), bevel=0.08)
    part.box("tin", (-38.4, 46, 54.0), (5.6, 7.6, 2.6), bevel=0.3)
    for k in range(4):
        part.box("print", (-37 + 5.4 * k, 40, 50.4), (3, 3, 1.8), bevel=0.0)
    # The receiver, under the front of the main plate.
    rx = Board("receiver", (15, 30), (51, 0), seed=6, fine=30)
    rx.traces(30)
    rx.chip(51, 4, 5, 5, 8)
    rx.keep(51, -11, 10, 7)
    rx.text(51, -4, "R12DSM", 1.8)
    rx.keep(51, -4, 9, 2.6)
    rx.scatter(16)
    rx.save()
    board_material("receiver")
    plate("Receiver", flat(rounded([(58.5, 15), (43.5, 15), (43.5, -15), (58.5, -15)], 1)), rx, -4.0, -2.8, root, faces_down=True)
    solder_on(part, rx, -4.0, True)
    part.box("strap", (51, 0, -1.4), (13, 26, 2.8), bevel=0.2)
    part.box("chip", (51, -4, -4.5), (5, 5, 1.0), bevel=0.08)
    part.box("alumina", (51, 11.6, -5.6), (8, 5, 3.2), bevel=0.2)
    for s in (-1, 1):                       # its two antennas, held along the front arms
        wire(part, "black", [(47 + 0 * s, s * 13.5, -4.6), (50, s * 21, -5.0), (57, s * 34, -3.2), (65, s * 58, -2.0), (74, s * 68, -2.0)], 0.7)
        wire(part, "alumina", [(74, s * 68, -2.0), (81, s * 75, -2.2), (86, s * 80.5, -2.6)], 0.55)

    # Light strips on the arms, as on the makers' drones; ours are off.
    for index, (x, y, _) in enumerate(ROTORS):
        turn = math.degrees(math.atan2(y, x))
        middle = Vector((x, y, 0)).normalized() * 103
        bar = "bar_front" if x > 0 else "bar_back"
        part.box("print", (middle.x, middle.y, 5.8), (47, 7.4, 1.6), turn, 0.3)
        part.box(bar, (middle.x, middle.y, 7.4), (45, 5.6, 1.9), turn, 0.8, steps=3)
        # The motor's three leads, along the underside of the arm to the controller.
        out = Vector((x, y, 0)).normalized()
        side = Vector((-out.y, out.x, 0))
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        for k in (-1, 0, 1):
            pad = Vector((sx * (10.5 + 7 * k), sy * 16.4, -10.2))
            points = [out * 128 + side * k * 2.2 + Vector((0, 0, -3.0)), out * 120 + side * k * 2.0 + Vector((0, 0, -2.1)), out * 100 + side * k * 1.9 + Vector((0, 0, -1.4)),
                      out * 78 + side * k * 1.9 + Vector((0, 0, -1.4)), out * 58 + side * k * sx * sy * 2.4 + Vector((0, 0, -3.0)),
                      Vector((pad.x * 0.72 + sx * 12, sy * 27.0, -8.0)), pad + Vector((0, sy * 4.5, -0.6)), pad]
            wire(part, "black", points, 0.95, 5)
        for far in (92, 116):
            spot = out * far
            tie(part, (spot.x, spot.y, 3.1), (16.6, 9.0), turn)
    part.finish(root)


def build_cables(root):
    part = Part("Cables")
    # The scanner's cable: out of its plug, down behind the plates, there it parts in two.
    wire(part, "black", [(-67, 0, 62.7), (-76, -1, 61.6), (-83, -7, 53), (-82, -20, 38), (-76, -32, 25), (-70, -40, 17)], 2.9, 7, 6)
    part.box("plastic", (-68.6, -42.4, 14.6), (9, 9, 12), 40, 1.6, steps=3)
    wire(part, "gray", [(-68, -45, 11), (-62, -56, 8), (-46, -66, 8), (-22, -73, 9.5), (-4, -76, 11), (6.5, -73, 11.2), (7, -66, 11.2)], 2.3, 6, 5)
    part.box("alumina", (7, -58.4, 11.2), (11.7, 15, 8.0), bevel=0.8)       # its network plug
    part.box("alumina", (7, -58, 15.8), (4.4, 12, 1.2), bevel=0.2)
    for s, colour in ((-1, "black"), (1, "red")):
        wire(part, colour, [(-70 + s, -39, 9), (-72 + s, -30, 2), (-66 + s, -18, -4.5), (-57, -11 + 1.4 * s, -6.2), (-54, -10.5 + 1.4 * s, -6.2)], 0.9)       # 12 V to the scanner
        wire(part, colour, [(-54, 7 + 1.7 * s, -6), (-62, 6 + 1.7 * s, -6.4), (-72, 0 + 1.7 * s, 0), (-73, -9 + 1.5 * s, 11), (-67, -17 + 1.4 * s, 19.6), (-55, -19.6 + 1.5 * s, 20.8)], 1.2, 6)       # and to the computer
    # The camera's USB cable, around the left side into the computer.
    wire(part, "black", [(60.8, 1, 34), (59.6, 8, 33), (63.0, 28, 29), (61.4, 61.0, 20), (57, 69, 13), (42, 74, 10.4), (22, 74, 11.6), (13.2, 70, 12.4), (13, 66, 12.4)], 2.1, 6, 5)
    part.box("plastic", (13, 58.4, 12.4), (15, 13, 7.6), bevel=1.0)
    # The USB serial board's, into the socket beside it.
    wire(part, "black", [(-46.4, 46, 54.2), (-54, 46.5, 53.6), (-61, 54, 47), (-60.9, 60.9, 32), (-52, 71, 16), (-30, 75, 11.6), (-8, 73, 12.0), (-1, 68, 12.4)], 1.4, 6, 4)
    part.box("plastic", (-43.8, 46, 54.0), (8, 9, 5), bevel=0.8)
    part.box("plastic", (-1.2, 58.0, 12.4), (12.4, 12, 7.0), bevel=1.0)
    # The flight controller's, on the right into the computer's double socket.
    part.box("plastic", (0, -23, -19.0), (10.5, 14, 5.4), bevel=1.2)
    wire(part, "black", [(0, -29, -19), (-1, -36, -18.4), (-6, -50, -13.5), (-12, -66, -4), (-13.4, -76, 5), (-12.6, -75, 11.4), (-12, -67, 12.6)], 1.4, 6, 4)
    part.box("plastic", (-12, -58.6, 12.8), (13.6, 13, 5.2), bevel=1.0)
    # Between the two controllers, and the receiver's three.
    for k, colour in enumerate(("red", "black", "yellow", "white", "green", "blue", "gray", "orange")):
        y = -4.4 + 1.25 * k
        wire(part, colour, [(21.5, y, -11.4), (24.6, y, -12.8), (24.2, y * 0.95 + 1, -17.4), (18.8, y * 0.8 + 1.6, -19.4), (15.4, y * 0.8 + 1.6, -18.8)], 0.42, 4, 1)
    for k, colour in enumerate(("red", "black", "white")):
        wire(part, colour, [(49.6 + 1.4 * k, 14, -5.6), (48 + 1.2 * k, 19, -7.6), (36 + k, 18 + k, -14), (20, 12 + k, -19.6), (-8 - k, 8 + k * 0.4, -20.4), (-13.6, 3 + k, -19.0)], 0.45)
    # Timing: the pulse to the scanner, the trigger to the camera, the time to the serial board.
    for k, colour in enumerate(("white", "purple")):
        wire(part, colour, [(-12.1 + 2.54 * k, 36.4, 54.6), (-14 + 2 * k, 34, 57), (-30 + k, 33.8, 52.8), (-44, 30 + k, 50.6), (-60, 18 + k, 49.6), (-72, 8 + k, 56), (-79, 2 + k, 58.4)], 0.42)
    for k, colour in enumerate(("yellow", "black")):
        wire(part, colour, [(33.6 + 2.54 * k, 36.4, 54.6), (38, 33 + k, 56.4), (48, 26 + k, 50.6), (62, 14 + k, 49.6), (74, 3 + k, 48.4), (74, 0 + k, 40), (70, -3 + k, 25), (66, -6 + k * 0.6, 21)], 0.42)
    for k, colour in enumerate(("green", "black", "red")):
        wire(part, colour, [(-7 + 2.54 * k, 55.6, 54.8), (-9 + 2 * k, 58.6, 57), (-18, 58 - k, 56.4), (-22 - k, 54 - k, 54.4), (-20, 50 - 2 * k, 53)], 0.42)
    # What holds them together.
    tie(part, (-71.4, -7, 8.8), (7, 7), 90)
    tie(part, (-80.8, -23, 35), (7, 7), 60, 3.0)
    tie(part, (59.3, 59.2, 20.5), (5.4, 10.0), 45, upright=True)
    tie(part, (-58.9, 58.9, 32), (5.4, 8.6), 135, upright=True)
    part.finish(root)


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = "Drone"
    make_materials()
    drone = bpy.data.collections.new("Drone")
    scene.collection.children.link(drone)
    root = bpy.data.objects.new("Drone", None)
    root.empty_display_size = 0.5
    drone.objects.link(root)
    for build in (build_frame, build_motors, build_propellers, build_controllers, build_power, build_computer, build_scanner, build_camera,
                  build_lights, build_small, build_cables):
        build(root)
    many = {thing.name: sum(len(p.vertices) - 2 for p in thing.data.polygons) for thing in drone.objects if thing.type == "MESH"}
    print("triangles", sum(many.values()), sorted(many.items(), key=lambda one: -one[1])[:9])
    studio(scene)
    settings(scene)
    for svg in (HERE / "textures").glob("*.svg"):
        svg.unlink()
    bpy.ops.file.pack_all()
    for image in bpy.data.images:                       # no paths of this computer in a file that is shared
        for packed in image.packed_files:
            packed.filepath = f"//textures/{image.name}"
    bpy.ops.wm.save_as_mainfile(filepath=str(HERE / "drone.blend"), compress=True)

    words = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if words:
        use_graphics_card()
        folder, *cameras = words[1:]
        scene.cycles.samples = 64
        scene.render.resolution_percentage = 60
        for name in cameras or ["Hero"]:
            scene.camera = bpy.data.objects[name]
            scene.render.filepath = f"{folder}/new_{name}.png"
            bpy.ops.render.render(write_still=True)


main()
