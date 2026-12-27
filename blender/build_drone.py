"""Builds the drone in Blender: a Crazyflie 2.1 with the thrust upgrade kit, AI-deck,
Flow deck v2, 3D distance sensors on all six sides and two lights, on a lit studio floor.

    blender -b --factory-startup -P build_drone.py             writes drone.blend
    blender -b --factory-startup -P build_drone.py -- preview  and a small render

Sizes are in millimetres here and 1 Blender unit = 10 mm there. x is forward, y left, z up.
The frame, motor mounts and battery come from Bitcraze's own model in ../assets.
"""

import math
import random
import sys
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector, noise
from mathutils.bvhtree import BVHTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from boards import PX, Board, dot_code, render  # noqa: E402

VENDOR = HERE.parent / "assets/bitcraze_crazyflie_2/assets"
S = 0.1
ROTORS = ((32.5, -32.5, 1), (-32.5, -32.5, -1), (-32.5, 32.5, 1), (32.5, 32.5, -1))
FLOOR = -12.5


# ---- materials --------------------------------------------------------------- #
MATS = {}


def material(name, color, rough=0.5, metal=0.0, bump=None, **extra):
    """A Principled material. ``bump`` is (noise scale, strength, detail)."""
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    tree, shader = m.node_tree, m.node_tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (*color, 1)
    shader.inputs["Roughness"].default_value = rough
    shader.inputs["Metallic"].default_value = metal
    for key, value in extra.items():
        shader.inputs[key.replace("_", " ")].default_value = value
    if bump:
        scale, strength, detail = bump
        where = tree.nodes.new("ShaderNodeTexCoord")
        grain = tree.nodes.new("ShaderNodeTexNoise")
        grain.inputs["Scale"].default_value = scale
        grain.inputs["Detail"].default_value = detail
        tree.links.new(where.outputs["Object"], grain.inputs["Vector"])
        node = tree.nodes.new("ShaderNodeBump")
        node.inputs["Strength"].default_value = strength
        node.inputs["Distance"].default_value = 0.01
        tree.links.new(grain.outputs["Fac"], node.inputs["Height"])
        tree.links.new(node.outputs["Normal"], shader.inputs["Normal"])
        # The same grain breaks up the shine.
        spread = tree.nodes.new("ShaderNodeMapRange")
        spread.inputs["To Min"].default_value = max(0.0, rough - 0.08)
        spread.inputs["To Max"].default_value = rough + 0.08
        tree.links.new(grain.outputs["Fac"], spread.inputs["Value"])
        tree.links.new(spread.outputs["Result"], shader.inputs["Roughness"])
    m.diffuse_color = (*color, 1)
    MATS[name] = m
    return m


def picture(tree, name, colour=False):
    node = tree.nodes.new("ShaderNodeTexImage")
    node.image = bpy.data.images.load(str(HERE / "textures" / f"{name}.png"), check_existing=True)
    node.image.colorspace_settings.name = "sRGB" if colour else "Non-Color"
    return node


def board_material(name):
    """A circuit board face from the three pictures boards.py draws."""
    m = material(f"pcb_{name}", (0.01, 0.01, 0.01), Coat_Weight=0.12, Coat_Roughness=0.25)
    tree, shader = m.node_tree, m.node_tree.nodes["Principled BSDF"]
    tree.links.new(picture(tree, f"{name}_color", True).outputs["Color"],
                   shader.inputs["Base Color"])
    split = tree.nodes.new("ShaderNodeSeparateColor")
    tree.links.new(picture(tree, f"{name}_metal").outputs["Color"], split.inputs["Color"])
    tree.links.new(split.outputs["Green"], shader.inputs["Roughness"])
    tree.links.new(split.outputs["Blue"], shader.inputs["Metallic"])
    bump = tree.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.6
    bump.inputs["Distance"].default_value = 0.006
    tree.links.new(picture(tree, f"{name}_height").outputs["Color"], bump.inputs["Height"])
    tree.links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    return m


def printed_material(name, picture_name, rough, metal, bump=None):
    m = material(name, (0.8, 0.8, 0.8), rough, metal, bump)
    tree, shader = m.node_tree, m.node_tree.nodes["Principled BSDF"]
    tree.links.new(picture(tree, picture_name, True).outputs["Color"],
                   shader.inputs["Base Color"])
    return m


def make_materials():
    material("edge", (0.30, 0.25, 0.15), 0.62, bump=(90, 0.15, 6))
    material("clear", (0.93, 0.96, 0.98), 0.09, bump=(9, 0.10, 3),
             Transmission_Weight=1.0, IOR=1.52)
    material("nickel", (0.72, 0.68, 0.62), 0.20, 1.0, bump=(26, 0.05, 8), Anisotropic=0.5)
    material("steel", (0.62, 0.62, 0.63), 0.22, 1.0)
    material("gold", (0.94, 0.70, 0.32), 0.22, 1.0, bump=(40, 0.05, 4))
    material("tin", (0.74, 0.73, 0.70), 0.28, 1.0, bump=(30, 0.25, 4))
    material("shield", (0.83, 0.72, 0.50), 0.30, 1.0, bump=(14, 0.12, 6))
    material("smoke", (0.20, 0.185, 0.175), 0.08, Transmission_Weight=1.0, IOR=1.55,
             Coat_Weight=0.3, Coat_Roughness=0.05)
    material("hub", (0.006, 0.006, 0.006), 0.16, bump=(30, 0.05, 3), Coat_Weight=0.5)
    material("plastic", (0.010, 0.010, 0.011), 0.42, bump=(70, 0.25, 4))
    material("pit", (0.001, 0.001, 0.001), 0.9)
    material("housing", (0.013, 0.013, 0.014), 0.48, bump=(45, 0.35, 5))
    material("chip", (0.013, 0.013, 0.014), 0.46, bump=(110, 0.35, 3))
    material("marking", (0.33, 0.32, 0.30), 0.7)
    material("ceramic", (0.32, 0.20, 0.11), 0.42, bump=(60, 0.2, 4))
    material("alumina", (0.78, 0.77, 0.74), 0.5)
    material("resistor", (0.012, 0.012, 0.013), 0.28)
    material("ferrite", (0.06, 0.06, 0.065), 0.55, bump=(50, 0.5, 6))
    material("window", (0.66, 0.70, 0.22), 0.12, Coat_Weight=1.0, Coat_Roughness=0.03)
    material("lens", (0.004, 0.006, 0.012), 0.03, Coat_Weight=1.0, Coat_Roughness=0.0,
             Coat_Tint=(0.55, 0.65, 1.0, 1))
    material("sensor", (0.05, 0.052, 0.06), 0.5, bump=(70, 0.3, 4))
    material("solder_dome", (0.80, 0.79, 0.76), 0.18, 1.0)
    material("tape", (0.62, 0.30, 0.03), 0.22, Transmission_Weight=0.35, Coat_Weight=0.6)
    for name, color in (("red", (0.55, 0.012, 0.010)), ("black", (0.012, 0.012, 0.012)),
                        ("white", (0.78, 0.77, 0.74)), ("blue", (0.015, 0.05, 0.45))):
        material(f"wire_{name}", color, 0.36, Coat_Weight=0.2)
    material("phosphor", (0.92, 0.80, 0.02), 0.55)
    material("optic", (0.97, 0.98, 0.98), 0.03, Transmission_Weight=1.0, IOR=1.585)
    material("optic_frosted", (0.95, 0.96, 0.97), 0.38, Transmission_Weight=1.0, IOR=1.585)
    material("led_blue", (0.0, 0.01, 0.10), 0.3, Emission_Color=(0.01, 0.10, 1.0, 1),
             Emission_Strength=5.0)
    material("led_green", (0.0, 0.08, 0.01), 0.3, Emission_Color=(0.01, 1.0, 0.08, 1),
             Emission_Strength=1.6)


# ---- geometry ---------------------------------------------------------------- #
class Part:
    """Collects pieces into one object."""

    def __init__(self, name):
        self.name, self.bm, self.mats = name, bmesh.new(), []
        self.uv = self.bm.loops.layers.uv.new("UVMap")

    def slot(self, mat):
        if mat not in self.mats:
            self.mats.append(mat)
        return self.mats.index(mat)

    def take(self, bm, mat, move=None):
        """Add ``bm`` (in mm), all of it in material ``mat``."""
        if move is not None:
            bm.transform(move)
        slot = self.slot(mat)
        for face in bm.faces:
            face.material_index = slot
        mesh = bpy.data.meshes.new("piece")
        bm.to_mesh(mesh)
        bm.free()
        self.bm.from_mesh(mesh)
        bpy.data.meshes.remove(mesh)

    def box(self, mat, at, size, turn=0.0, bevel=0.06, move=None, steps=2):
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0)
        bmesh.ops.scale(bm, vec=size, verts=bm.verts)
        if bevel:
            bmesh.ops.bevel(bm, geom=bm.edges[:], offset=min(bevel, min(size) * 0.4),
                            segments=steps, profile=0.5, affect="EDGES")
        place = Matrix.Translation(at) @ Matrix.Rotation(math.radians(turn), 4, "Z")
        self.take(bm, mat, move @ place if move is not None else place)

    def lathe(self, mat, profile, move, around=64):
        """Spin a list of (radius, height) about z."""
        bm = bmesh.new()
        rings = []
        for r, z in profile:
            if r <= 1e-6:
                rings.append([bm.verts.new((0, 0, z))])
            else:
                rings.append([bm.verts.new((r * math.cos(a), r * math.sin(a), z)) for a in
                              (2 * math.pi * k / around for k in range(around))])
        for low, high in zip(rings, rings[1:]):
            for k in range(around):
                n = (k + 1) % around
                corners = [low[k % len(low)], low[n % len(low)],
                           high[n % len(high)], high[k % len(high)]]
                corners = list(dict.fromkeys(corners))
                if len(corners) > 2:
                    bm.faces.new(corners)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
        self.take(bm, mat, move)

    def tube(self, mat, points, radius, steps=14, round_=3):
        """A wire along a smooth curve through ``points``."""
        curve = bpy.data.curves.new("wire", "CURVE")
        curve.dimensions, curve.bevel_depth = "3D", radius
        curve.bevel_resolution, curve.resolution_u, curve.use_fill_caps = round_, steps, True
        line = curve.splines.new("BEZIER")
        line.bezier_points.add(len(points) - 1)
        for knot, p in zip(line.bezier_points, points):
            knot.co = p
            knot.handle_left_type = knot.handle_right_type = "AUTO"
        thing = bpy.data.objects.new("wire", curve)
        mesh = bpy.data.meshes.new_from_object(thing)
        bm = bmesh.new()
        bm.from_mesh(mesh)
        bpy.data.objects.remove(thing)
        bpy.data.curves.remove(curve)
        bpy.data.meshes.remove(mesh)
        self.take(bm, mat)

    def pair(self, mats, points, radius, apart, turns):
        """Two wires twisted round each other along a smooth curve through ``points``. They come
        together from ``apart`` mm at the first point and part again to that at the last one."""
        fine = []
        ends = [points[0] * 2 - points[1], *points, points[-1] * 2 - points[-2]]
        for a, b, c, d in zip(ends, ends[1:], ends[2:], ends[3:]):
            fine += [0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t
                            + (3 * b - a - 3 * c + d) * t ** 3) for t in (k / 24 for k in range(24))]
        fine.append(points[-1])
        far = [0.0]
        for a, b in zip(fine, fine[1:]):
            far.append(far[-1] + (b - a).length)
        side = Vector((-points[0].y, points[0].x, 0)).normalized()
        lines = ([], [])
        for k, p in enumerate(fine):
            along = (fine[min(k + 1, len(fine) - 1)] - fine[max(k - 1, 0)]).normalized()
            up = along.cross(side).normalized()
            t = far[k] / far[-1]
            loose = max(0.0, 1 - t / 0.13, 1 - (1 - t) / 0.1)
            loose = loose * loose * (3 - 2 * loose)
            wide = radius * 1.04 * (1 - loose) + apart / 2 * loose
            a = 2 * math.pi * round(turns) * min(1.0, max(0.0, (t - 0.07) / 0.86))
            off = (side * math.cos(a) + up * math.sin(a)) * wide
            lines[0].append(p + off)
            lines[1].append(p - off)
        for mat, line in zip(mats, lines):
            self.tube(mat, line, radius, steps=1, round_=2)

    def header(self, y, z0, high, x0=-9.0, count=10, deep=1.2, move=None):
        """A black 2 mm socket strip with a hole per pin, open at the top."""
        bm = bmesh.new()
        top, half, hole = z0 + high, 1.0, 0.45
        for k in range(count):
            x = x0 + 2 * k
            cut = 0.96 if 0 < k < count - 1 else 1.0
            out = [(x - cut, y - half), (x + cut, y - half), (x + cut, y + half),
                   (x - cut, y + half)]
            into = [(x - hole, y - hole), (x + hole, y - hole), (x + hole, y + hole),
                    (x - hole, y + hole)]
            a = [bm.verts.new((*p, z0)) for p in out]
            b = [bm.verts.new((*p, top)) for p in out]
            c = [bm.verts.new((*p, top - 0.18)) for p in into]
            c2 = [bm.verts.new((p[0] + (p[0] - x) * 0.35, p[1] + (p[1] - y) * 0.35, top))
                  for p in into]
            d = [bm.verts.new((*p, top - deep)) for p in into]
            for i in range(4):
                j = (i + 1) % 4
                bm.faces.new((a[i], a[j], b[j], b[i]))
                bm.faces.new((b[i], b[j], c2[j], c2[i]))
                bm.faces.new((c2[i], c2[j], c[j], c[i]))
                bm.faces.new((c[i], c[j], d[j], d[i]))
            bm.faces.new(d)
            bm.faces.new(a[::-1])
        self.take(bm, "plastic", move)

    def finish(self, parent, angle=35, bevel=0.0):
        self.bm.transform(Matrix.Scale(S, 4))
        for face in self.bm.faces:
            face.smooth = True
        mesh = bpy.data.meshes.new(self.name)
        self.bm.to_mesh(mesh)
        self.bm.free()
        for mat in self.mats:
            mesh.materials.append(MATS[mat])
        mesh.set_sharp_from_angle(angle=math.radians(angle))
        thing = bpy.data.objects.new(self.name, mesh)
        parent.users_collection[0].objects.link(thing)
        thing.parent = parent
        if bevel:
            soft = thing.modifiers.new("Bevel", "BEVEL")
            soft.width, soft.segments = bevel * S, 2
            soft.limit_method, soft.angle_limit = "ANGLE", math.radians(40)
        return thing


def vendor(number):
    """One of Bitcraze's meshes as a bmesh in mm, centred, its pin rows along x."""
    bpy.ops.wm.obj_import(filepath=str(VENDOR / f"cf2_{number}.obj"), forward_axis="Y",
                          up_axis="Z")
    thing = bpy.context.selected_objects[0]
    bm = bmesh.new()
    bm.from_mesh(thing.data)
    mesh = thing.data
    bpy.data.objects.remove(thing)
    bpy.data.meshes.remove(mesh)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    off = Vector((0.65, 0.72, 0)) if number in (4, 5, 6) else Vector((0, 0, 0))
    bm.transform(Matrix.Rotation(-math.pi / 2, 4, "Z") @ Matrix.Translation(off)
                 @ Matrix.Scale(1000, 4))
    return bm


def in_polygon(x, y, points):
    hit = False
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            hit = not hit
    return hit


def flat(outline, holes=()):
    """A filled outline at z = 0 with holes in it."""
    bm = bmesh.new()
    for loop in (outline, *holes):
        verts = [bm.verts.new((x, y, 0)) for x, y in loop]
        for a, b in zip(verts, verts[1:] + verts[:1]):
            bm.edges.new((a, b))
    bmesh.ops.triangle_fill(bm, use_beauty=True, use_dissolve=False, edges=bm.edges[:])
    return bm


def rounded(points, radius, steps=5):
    """Round the corners of an outline."""
    out = []
    for before, here, after in zip(points[-1:] + points[:-1], points, points[1:] + points[:1]):
        p = Vector(here)
        a, b = Vector(before) - p, Vector(after) - p
        r = min(radius, a.length * 0.45, b.length * 0.45)
        a, b = p + a.normalized() * r, p + b.normalized() * r
        for k in range(steps + 1):
            t = k / steps
            out.append(tuple((1 - t) ** 2 * a + 2 * t * (1 - t) * p + t * t * b))
    return out


def plate(name, bm, board, z0, z1, parent, faces_down=False, solid=False):
    """A circuit board: ``board``'s picture on one face, plain tracks on the other."""
    if not solid:
        top = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
        bmesh.ops.translate(bm, vec=(0, 0, z1 - z0),
                            verts=[v for v in top["geom"] if isinstance(v, bmesh.types.BMVert)])
        bmesh.ops.translate(bm, vec=(0, 0, z0), verts=bm.verts)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.normal_update()
    uv = bm.loops.layers.uv.verify()
    flip = -1 if faces_down else 1
    (w, h), (cx, cy) = board.size, board.centre
    for face in bm.faces:
        up = face.normal.z * flip
        face.material_index = 0 if up > 0.5 else 1 if up < -0.5 else 2
        for loop in face.loops:
            x, y = loop.vert.co.x, loop.vert.co.y * flip
            loop[uv].uv = (((x - cx) / w + 0.5, (y - cy) / h + 0.5) if up > 0.5
                           else (x / 76 + 0.5, -y / 76 + 0.5))
    bm.transform(Matrix.Scale(S, 4))
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for mat in (f"pcb_{board.name}", "pcb_back", "edge"):
        mesh.materials.append(MATS[mat])
    thing = bpy.data.objects.new(name, mesh)
    parent.users_collection[0].objects.link(thing)
    thing.parent = parent
    return thing


def label(words, size, at, parent, turn=0.0, mat="marking", tip=0.0):
    curve = bpy.data.curves.new(f"text {words[:12]}", "FONT")
    curve.body, curve.size = words, size * S
    curve.align_x, curve.align_y = "CENTER", "CENTER"
    thing = bpy.data.objects.new(curve.name, curve)
    curve.materials.append(MATS[mat])
    thing.location = Vector(at) * S
    thing.rotation_euler = (math.radians(tip), 0, math.radians(turn))
    parent.users_collection[0].objects.link(thing)
    thing.parent = parent


def solder_on(part, board, z, down=False):
    """The board's small parts. ``z`` is the surface they sit on."""
    way = -1 if down else 1
    for x, y, turn, long, wide, high, kind in board.passives:
        y *= way
        body = {"C": "ceramic", "R": "alumina", "L": "ferrite"}[kind]
        high = high * (0.6 if kind == "R" else 1.0)
        middle = z + way * (high / 2 + 0.03)
        part.box(body, (x, y, middle), (long * 0.62, wide * 0.96, high * 0.97), turn, 0.04)
        if kind == "R":
            part.box("resistor", (x, y, z + way * (high + 0.03)),
                     (long * 0.58, wide * 0.9, 0.05), turn, 0.0)
        for s in (-1, 1):
            a = math.radians(turn)
            part.box("tin", (x + s * long * 0.38 * math.cos(a), y + s * long * 0.38 * math.sin(a),
                             middle), (long * 0.25, wide, high), turn, 0.07)


def laser(part, move):
    """A VL53L1x: 4.9 x 2.5 x 1.56 mm, looking along +z of ``move``."""
    part.box("chip", (0, 0, 0.78), (4.9, 2.5, 1.56), bevel=0.08, move=move)
    for x in (-1.05, 1.15):
        part.box("window", (x, 0, 1.57), (1.25, 1.45, 0.08), bevel=0.03, move=move)


def zones(part, move):
    """A VL53L5CX: 6.4 x 3.0 x 1.5 mm, looking along +z of ``move``. The light leaves by the
    small window and comes back through the lens in the big one."""
    part.box("chip", (0, 0, 0.72), (6.4, 3.0, 1.44), bevel=0.08, move=move)
    part.box("window", (-2.0, 0, 1.46), (1.2, 1.5, 0.08), bevel=0.03, move=move)
    part.box("pit", (1.35, 0, 1.45), (2.3, 2.1, 0.04), bevel=0.0, move=move)
    part.lathe("lens", [(0.85, 1.45), (0.7, 1.52), (0.4, 1.57), (0, 1.59)],
               move @ Matrix.Translation((1.35, 0, 0)), 40)


# ---- the parts of the drone -------------------------------------------------- #
def build_frame(root):
    rng = random.Random(4)
    frame = vendor(5)
    loops = []
    bm = frame
    bm.verts.ensure_lookup_table()
    # Keep the circuit board; the socket strips above it are rebuilt in detail.
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if v.co.z > 6], context="VERTS")
    tree = BVHTree.FromBMesh(bm)

    def inside(x, y):
        return tree.ray_cast(Vector((x, y, 20)), Vector((0, 0, -1)))[0] is not None

    board = Board("frame", (62, 62), seed=11, inside=inside)
    board.traces(230)
    for y in (-10.9, 10.9):
        board.pin_row(y)
    board.keep(0, 0, 30, 20.5)
    for sx in (-1, 1):
        for sy in (-1, 1):
            along = math.degrees(math.atan2(sy, sx))
            text = along if sx > 0 else along + 180
            board.text(sx * 20.4, sy * 20.4, "crazyflie 2.1" if sy < 0 else "bitcraze.io", 1.7,
                       text)
            board.keep(sx * 20.4, sy * 20.4, 6, 6)
            for k in (-0.8, 0.8):
                a = math.radians(along)
                board.rect("tin", sx * 27.6 - k * math.sin(a), sy * 27.6 + k * math.cos(a),
                           1.6, 1.1, along)
    back = min(-x / 10 for x in range(0, 300) if inside(-x / 10, 2.0))
    for y in (-2.2, 6.2):                   # the USB socket's feet
        board.rect("tin", back + 1.3, y, 2.0, 1.2)
    board.keep(back + 1.5, 2.0, 5, 9.5)
    for y in (-5.15, -3.65):                # the battery's lead
        board.rect("tin", -13.3, y, 1.3, 1.1)
    board.keep(-13.3, -4.4, 2.0, 3.2)
    board.scatter(80)
    board.save()
    board_material("frame")
    plate("Frame board", bm, board, 0, 0, root, solid=True)

    part = Part("Frame parts")
    solder_on(part, board, 4.2)
    # USB socket over the back edge, a little left of the middle, as in Bitcraze's photos.
    part.box("steel", (back - 0.9, 2.0, 5.5), (5.0, 7.4, 2.5), bevel=0.5, steps=4)
    part.box("pit", (back - 3.38, 2.0, 5.5), (0.12, 6.2, 1.5), bevel=0.0)
    # Lights: blue at the back, green at the front, as on the real one.
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * 15.6, sy * 15.6
            part.box("alumina", (x, y, 4.45), (1.6, 0.9, 0.45), math.degrees(math.atan2(sy, sx)))
            part.box("led_blue" if sx < 0 else "led_green", (x, y, 4.78), (0.8, 0.75, 0.3),
                     math.degrees(math.atan2(sy, sx)), 0.08)
    part.finish(root)
    for sy in (-1, 1):                      # the blue lights spill onto what is around them
        glow = bpy.data.lights.new("Blue glow", "POINT")
        glow.energy, glow.color, glow.shadow_soft_size = 6.0, (0.03, 0.16, 1.0), 0.04
        lamp = bpy.data.objects.new("Blue glow", glow)
        lamp.location = Vector((-15.6, sy * 15.6, 6.2)) * S
        root.users_collection[0].objects.link(lamp)
        lamp.parent = root

    pins = Part("Pins")
    for y in (-10.9, 10.9):
        for k in range(10):
            pins.box("gold", (2 * k - 9, y, 6.2), (0.5, 0.5, 24.4), bevel=0.1)
    pins.finish(root)

    under = Part("Lower sockets")
    for y in (-10.9, 10.9):
        under.header(y, 4.2, 3.6)
    under.finish(root)


def build_holder(root):
    """The battery holder board over the battery, with the sockets on it."""
    bm = vendor(1)
    board = Board("holder", (22, 29), seed=5)
    for y in (-10.9, 10.9):
        board.pin_row(y)
    for x, words in ((-9.2, "CF battery holder"), (9.2, "www.bitcraze.io")):
        board.text(x, 0, words, 1.25, 90)
    board.text(0.2, 0, "Rev.A", 1.1, 90)
    board.save()
    board_material("holder")
    plate("Battery holder", bm, board, 0, 0, root, solid=True)
    part = Part("Holder sockets")
    for y in (-10.9, 10.9):
        part.header(y, 12.0, 2.9)
    part.finish(root)


BATTERY = 3.2                               # how far ahead of the middle it sits, clear of the USB socket


def build_battery(root):
    """A soft foil pouch: 30 x 20 x 7 mm, crumpled, with its label."""
    rng = random.Random(8)
    w, h = 30.6, 20.6
    text = "".join(
        f'<text x="{x}" y="{y}" font-family="DejaVu Sans" font-size="{s}" fill="#15161a" '
        f'font-weight="{b}">{t}</text>' for x, y, s, b, t in (
            (-12.5, -5.2, 2.5, "bold", "3.7V  250mAh"), (-12.5, -2.0, 1.6, "normal",
             "Li-Po  0.93Wh  1S"), (-12.5, 0.6, 1.5, "normal", "LP 702030  15C"),
            (-12.5, 6.4, 3.0, "bold", "+   -")))
    render(f'<svg xmlns="http://www.w3.org/2000/svg" width="{int(w*PX)}" height="{int(h*PX)}" '
           f'viewBox="{-w/2} {-h/2} {w} {h}"><rect x="{-w/2}" y="{-h/2}" width="{w}" '
           f'height="{h}" fill="#e6e7e9"/>{text}'
           f'{dot_code(rng, 5.0, -6.0, 6.2)}</svg>', "battery").wait()
    printed_material("foil", "battery", 0.27, 0.90, bump=(3.2, 0.22, 5))

    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2.0)
    bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=70, use_grid_fill=True)
    uv = bm.loops.layers.uv.verify()
    for v in bm.verts:
        x, y, z = v.co
        # Round the edges, then bulge the middle and crumple the skin.
        n = 7.0
        r = (abs(x) ** n + abs(y) ** n + abs(z) ** n) ** (1 / n)
        x, y, z = x / r, y / r, z / r
        px, py = x * 14.9, y * 10.0
        pz = z * (3.15 + 0.35 * (1 - x * x) * (1 - y * y))
        p = Vector((px, py, pz))
        crease = noise.multi_fractal(p * 0.33, 1.0, 2.1, 4) - 1.0
        ends = max(0.0, abs(x) - 0.72) * 2.2
        p += Vector((x * 0.25, y * 0.35, z * 0.25)) * crease * (0.28 + ends * 1.5)
        v.co = p + Vector((BATTERY, 0, 7.75))
    for face in bm.faces:
        for loop in face.loops:
            loop[uv].uv = ((loop.vert.co.x - BATTERY) / w + 0.5, loop.vert.co.y / h + 0.5)
    part = Part("Battery")
    part.take(bm, "foil")
    part.finish(root, angle=80)

    ends = Part("Battery leads")
    ends.box("tape", (BATTERY - 15.0, 0, 7.6), (0.9, 17.5, 4.4), bevel=0.3)
    # Its plug is pushed into the one on the board's own lead, and the two lie tucked in behind
    # the board, on the AI-deck. The board's lead is soldered to its back edge.
    x, z = -19.0, -0.1
    for s, colour in ((-1, "red"), (1, "black")):
        ends.tube(f"wire_{colour}", [(BATTERY - 15.2, 4.6 - s * 1.0, 8.0), (-17.6, 6.6 - s * 0.8, 7.7),
                                     (-20.2 + s * 0.4, 9.6 - s * 0.3, 4.6), (x + s * 0.75, 9.4, 1.0),
                                     (x + s * 0.75, 6.6, z)], 0.55)
        ends.tube(f"wire_{colour}", [(x + s * 0.75, -2.6, z), (x + s * 0.7, -5.2, z + 0.1),
                                     (-18.2 + s * 0.6, -7.6, 1.9), (-15.9 + s * 0.3, -6.6 - s * 0.6, 4.3),
                                     (-13.3, -4.4 - s * 0.75, 4.7)], 0.55)
        ends.lathe("solder_dome", [(0.8, 0), (0.7, 0.3), (0.4, 0.6), (0, 0.7)],
                   Matrix.Translation((-13.3, -4.4 - s * 0.75, 4.2)), 20)
    ends.box("plastic", (x, 5.2, z), (4.5, 3.6, 3.2), bevel=0.5)               # shrink sleeve
    ends.box("alumina", (x, 2.6, z), (4.0, 2.6, 2.7), bevel=0.2)            # the battery's plug
    ends.box("alumina", (x, -0.6, z), (5.0, 4.4, 3.3), bevel=0.25)          # the board's
    ends.box("alumina", (x, 1.1, z + 1.75), (1.6, 2.4, 0.5), bevel=0.12)    # the catch
    ends.finish(root)


def build_mounts(root):
    part = Part("Motor mounts")
    part.take(vendor(6), "clear")
    for x, y, _ in ROTORS:                  # two small hooks under each arm hold its wires
        turn = Matrix.Rotation(math.atan2(y, x), 4, "Z")
        for r, s in ((28.5, 1), (35.5, -1)):
            part.box("clear", (r, s * 0.55, -0.85), (1.5, 3.1, 0.6), bevel=0.15, move=turn)
            part.box("clear", (r, -s * 0.85, -0.45), (1.5, 0.5, 0.7), bevel=0.12, move=turn)
    part.finish(root, angle=30, bevel=0.14)

    motors = Part("Motors")
    can = [(0, -5.4), (2.9, -5.4), (3.3, -5.25), (3.5, -5.0), (3.5, 13.9), (3.42, 14.3),
           (3.15, 14.55), (1.5, 14.6), (1.45, 14.9), (1.05, 15.0), (0.95, 14.8), (0, 14.8)]
    for index, (x, y, spin) in enumerate(ROTORS):
        at = Matrix.Translation((x, y, 0))
        motors.lathe("nickel", can, at)
        motors.lathe("plastic", [(0, -5.75), (2.55, -5.75), (2.7, -5.6), (2.7, -5.3)], at)
        motors.lathe("steel", [(0.5, 14.8), (0.5, 19.5), (0, 19.6)], at, 24)
        # Its two wires, twisted together, go under the arm and end in a plug. The plug is in
        # the motor's socket under the root of the arm, where Bitcraze's drawing has it.
        out = Vector((x, y, 0)).normalized()
        reach = Vector((x, y, 0)).length
        motors.pair(("wire_black", "wire_white"),
                    [out * (reach - back) + Vector((0, 0, z)) for back, z in (
                        (1.0, -5.7), (3.0, -6.5), (5.4, -4.6), (7.2, -1.4), (10.4, 0.35),
                        (17.4, 0.35), (21.3, 0.8), (22.6, 0.95))], 0.33, 1.25, 6)
        turn = Matrix.Rotation(math.atan2(y, x), 4, "Z")
        for s in (-1, 1):                   # the socket: a box open towards the motor
            motors.box("alumina", (19.5, s * 1.9, 0.98), (4.4, 0.6, 3.2), bevel=0.12, move=turn)
        motors.box("alumina", (19.5, 0, -0.35), (4.4, 4.2, 0.55), bevel=0.12, move=turn)
        motors.box("alumina", (19.5, 0, 2.3), (4.4, 4.2, 0.55), bevel=0.12, move=turn)
        motors.box("alumina", (17.6, 0, 0.98), (0.6, 4.2, 3.0), bevel=0.12, move=turn)
        for s in (-1, 1):
            motors.box("tin", (17.1, s * 0.625, 2.42), (0.8, 0.4, 0.3), bevel=0.06, move=turn)
        motors.box("alumina", (21.1, 0, 0.98), (4.6, 2.9, 1.9), bevel=0.15, move=turn)
        motors.box("alumina", (22.7, 0, -0.1), (0.9, 1.6, 0.4), bevel=0.1, move=turn)
    motors.finish(root)


def build_propellers(root):
    """51 mm two-blade propellers in smoky plastic."""
    for index, (x, y, spin) in enumerate(ROTORS):
        part = Part(f"Propeller {index + 1}")
        for half in (0, math.pi):
            bm = bmesh.new()
            rows, across = 46, 15
            grid = []
            for i in range(rows + 1):
                t = i / rows
                r = 1.6 + t * 23.9
                chord = 3.4 + 5.6 * math.sin(math.pi * min(1.0, (t * 1.25) ** 0.8) / 2) \
                    - 1.9 * max(0.0, t - 0.55) / 0.45
                end = max(0.0, (t - 0.9) / 0.1)
                chord *= math.sqrt(max(0.0, 1 - end ** 3)) * 0.999 + 0.001
                twist = math.radians(33 - 23 * t ** 0.75)
                thick = 1.25 - 0.75 * t ** 0.6
                bend = -1.0 * math.sin(math.pi * t) * 0.5
                row = []
                for skin in (1, -1):
                    for j in range(across + 1):
                        s = (1 - math.cos(math.pi * j / across)) / 2
                        if skin < 0:
                            s = 1 - s
                            if j in (0, across):
                                continue
                        body = 2.6 * (0.2969 * math.sqrt(s) - 0.126 * s - 0.3516 * s ** 2
                                      + 0.2843 * s ** 3 - 0.1036 * s ** 4)
                        camber = 0.10 * chord * 4 * s * (1 - s)
                        a = (0.42 - s) * chord + bend
                        b = camber + skin * body * thick
                        row.append(bm.verts.new((
                            r, spin * (a * math.cos(twist) - b * math.sin(twist)),
                            a * math.sin(twist) + b * math.cos(twist))))
                grid.append(row)
            for low, high in zip(grid, grid[1:]):
                for k in range(len(low)):
                    n = (k + 1) % len(low)
                    bm.faces.new((low[k], low[n], high[n], high[k]))
            bm.faces.new(grid[0])
            bm.faces.new(grid[-1])
            bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
            part.take(bm, "smoke", Matrix.Rotation(half, 4, "Z"))
        part.lathe("hub", [(0, -1.9), (2.1, -1.9), (2.45, -1.7), (2.55, -1.2), (2.55, 1.2),
                           (2.45, 2.0), (2.1, 2.75), (1.5, 3.3), (0.75, 3.6), (0.6, 3.6),
                           (0.55, 3.3), (0, 3.3)], Matrix.Identity(4), 56)
        thing = part.finish(root, angle=50)
        thing.location = Vector((x, y, 17.4)) * S
        thing.rotation_euler.z = math.radians((8, 20, 158, 162)[index])


def build_depth_deck(root):
    """Our own deck on top: five 3D sensors, in place of Bitcraze's Multi-ranger deck."""
    quarter = [(19.4, 5.2), (14.2, 5.2), (12.4, 7.0), (12.4, 12.4), (7.0, 12.4), (5.2, 14.2),
               (5.2, 19.4)]
    outline = []
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        corner = [(sx * x, sy * y) for x, y in quarter]
        outline += corner if sx * sy > 0 else corner[::-1]
    cut = [(4.6, 8.4), (8.6, 8.4), (8.6, 5.0), (6.6, 5.0)]
    holes = [rounded([(sx * x, sy * y) for x, y in cut], 0.7) for sx in (-1, 1) for sy in (-1, 1)]

    def inside(x, y):
        return in_polygon(x, y, outline) and not any(in_polygon(x, y, h) for h in holes)

    z0, z1 = 15.9, 16.9
    board = Board("depth", (40, 40), seed=8, inside=inside)
    board.traces(110)
    for y in (-10.9, 10.9):
        board.pin_row(y)
        board.keep(0, y, 21, 2.4)
    board.text(-9.9, 0.9, "3D", 1.8)
    board.text(-9.9, -1.1, "x 6", 1.1)
    board.text(11.4, 0, "FRONT", 1.05, -90)
    board.keep(-9.9, 0, 3.4, 4)
    board.keep(11.4, 0, 1.6, 5)
    for x, y, w, h in ((18.2, 0, 3.0, 10), (-18.2, 0, 3.0, 10), (0, 18.2, 10, 3.0),
                       (0, -18.2, 10, 3.0)):
        for k in range(6):
            board.rect("tin", x + (k * 1.5 - 3.75 if w > h else 0),
                       y + (k * 1.5 - 3.75 if h > w else 0), 1.0, 1.0, r=0.5)
        board.keep(x, y, w, h)
    board.chip(-2.0, 0, 3.0, 6.4, 0)
    board.chip(3.1, 1.2, 3.0, 4.4, 0)
    board.chip(2.6, -4.0, 2.9, 1.6, 0)
    for k in range(6):
        for s in (-1, 1):
            board.rect("tin", 3.1 + s * 2.0, 1.2 + k * 0.7 - 1.75, 0.8, 0.35)
    board.scatter(18)
    board.save()
    board_material("depth")
    plate("3D sensor board", flat(outline, holes), board, z0, z1, root)

    part = Part("3D sensor parts")
    solder_on(part, board, z1)
    zones(part, Matrix.Translation((-2.0, 0, z1)) @ Matrix.Rotation(math.pi / 2, 4, "Z"))
    # The chip that switches the sensors on one by one, and their voltage regulator.
    part.box("chip", (3.1, 1.2, z1 + 0.55), (3.0, 4.4, 1.0))
    for k in range(6):
        for s in (-1, 1):
            part.box("tin", (3.1 + s * 1.85, 1.2 + k * 0.7 - 1.75, z1 + 0.22), (0.9, 0.3, 0.16),
                     bevel=0.03)
    label("PCA9554", 0.75, (3.1, 1.2, z1 + 1.06), root, 90)
    part.box("chip", (2.6, -4.0, z1 + 0.6), (2.9, 1.6, 1.1))
    for x in (-0.95, 0, 0.95):
        for s in (-1, 1):
            if x or s < 0:
                part.box("tin", (2.6 + x, -4.0 + s * 1.15, z1 + 0.16), (0.4, 0.8, 0.15), bevel=0.03)
    for y in (-10.9, 10.9):
        part.header(y, z1, 3.4)
    for turn in (0, 90, 180, 270):
        side = Matrix.Rotation(math.radians(turn), 4, "Z") @ Matrix.Translation((19.0, 0, z1))
        part.box("edge", (0, 0, 2.45), (0.8, 9.6, 4.7), bevel=0.03, move=side)
        for face in (-0.41, 0.41):
            part.box("resistor", (face, 0, 2.45), (0.02, 9.4, 4.55), bevel=0.0, move=side)
        out = side @ Matrix.Translation((0.42, 0, 2.6)) @ Matrix.Rotation(math.pi / 2, 4, "Y") \
            @ Matrix.Rotation(math.pi / 2, 4, "Z")
        zones(part, out)
        for k in range(6):
            y = k * 1.5 - 3.75
            part.lathe("solder_dome", [(0.58, 0), (0.47, 0.28), (0.24, 0.5), (0, 0.55)],
                       side @ Matrix.Translation((-0.9, y, 0)), 20)
            part.box("tin", (-0.55, y, 0.6), (0.3, 0.6, 0.9), bevel=0.1, move=side)
        for y in (-4.1, 4.1):
            part.box("ceramic", (0.62, y, 1.5), (0.45, 0.6, 1.1), move=side)
    part.finish(root)


def build_depth_under(root):
    """The sixth 3D sensor, looking down: a small board of its own under the AI-deck."""
    outline = rounded([(18.3, 5.5), (11.3, 5.5), (11.3, -5.5), (18.3, -5.5)], 0.8)
    z0, z1 = -8.4, -7.6
    board = Board("under", (7, 11), (14.8, 0), seed=5, inside=lambda x, y: in_polygon(x, y, outline))
    board.traces(20)
    board.chip(14.8, 0, 3.0, 6.4, 0)
    for y in (-4.6, 4.6):
        for k in range(3):
            board.rect("tin", 13.0 + 1.8 * k, y, 0.9, 0.9, r=0.45)
        board.keep(14.8, y, 6, 1.6)
    board.scatter(4)
    board.save()
    board_material("under")
    plate("Downward 3D sensor board", flat(outline), board, z0, z1, root, faces_down=True)

    part = Part("Downward 3D sensor parts")
    solder_on(part, board, z0, down=True)
    over = Matrix.Translation((14.8, 0, z0)) @ Matrix.Rotation(math.pi, 4, "X")
    zones(part, over @ Matrix.Rotation(math.pi / 2, 4, "Z"))
    for y in (-4.6, 4.6):
        part.box("plastic", (14.8, y, (z1 - 5.4) / 2), (5.6, 1.6, 2.2), bevel=0.08)
        for k in range(3):
            part.lathe("solder_dome", [(0.45, 0), (0.36, 0.2), (0.18, 0.36), (0, 0.4)],
                       over @ Matrix.Translation((1.8 * k - 1.8, y, 0)), 20)
    part.finish(root)


def build_ai_deck(root):
    """AI-deck 1.1 underneath, parts up, its camera looking forward."""
    pixels = [(290, 122), (297, 115), (423, 115), (430, 122), (430, 172), (462, 178), (481, 195),
              (481, 378), (468, 384), (432, 428), (405, 455), (405, 497), (318, 497), (318, 455),
              (288, 428), (252, 384), (239, 378), (239, 195), (258, 178), (290, 172)]

    def spot(px, py):                       # from the datasheet's drawing
        return (276 - py) * 0.1187, (360 - px) * 0.1187

    outline = [spot(*p) for p in pixels]
    z0, z1 = -5.4, -4.4
    board = Board("ai", (47, 30), (-3.5, 0), seed=21,
                  inside=lambda x, y: in_polygon(x, y, outline))
    board.traces(170)
    for y in (-10.9, 10.9):
        board.pin_row(y)
    chips = ((*spot(348, 254), 7.0, 7.0, 12, "GWT\nGAP8", 1.5),
             (*spot(330, 328), 8.0, 6.0, 0, "HyperFlash\n512Mb", 0.85))
    for x, y, w, h, pins, _, _ in chips:
        board.chip(x, y, w, h, pins)
    coil, button = spot(397, 203), spot(391, 352)
    board.keep(*coil, 5, 5)
    board.keep(*button, 4.6, 4.6)
    wifi = spot(360, 437)
    board.keep(wifi[0], 0, 15, 12)
    board.keep(17, 0, 9, 17)
    board.text(-9.6, 6.0, "AI-deck", 1.9, 90)
    board.text(8.0, 7.6, "UP", 1.2, -90)
    board.keep(-9.6, 6.0, 2.4, 7)
    board.scatter(70)
    board.save()
    board_material("ai")
    plate("AI-deck board", flat(outline), board, z0, z1, root)

    part = Part("AI-deck parts")
    solder_on(part, board, z1)
    for x, y, w, h, _, words, size in chips:
        part.box("chip", (x, y, z1 + 0.5), (w, h, 0.9), bevel=0.05)
        label(words, size, (x, y, z1 + 0.96), root, -90)
    part.box("ferrite", (*coil, z1 + 1.1), (4.0, 4.0, 2.1), bevel=0.45, steps=3)
    label("220", 1.3, (*coil, z1 + 2.16), root, -90)
    part.box("tin", (*button, z1 + 0.7), (3.4, 3.4, 1.3), bevel=0.15)
    part.lathe("plastic", [(0.85, 1.3), (0.85, 1.9), (0.7, 2.0), (0, 2.0)],
               Matrix.Translation((*button, z1)), 32)
    for y in (-10.9, 10.9):
        part.header(y, z1, 4.3)
    # The wifi module under its metal lid, with its antenna and sticker.
    x, y = wifi
    part.box("edge", (x, y, z1 + 0.4), (14, 10.2, 0.8), bevel=0.05)
    part.box("shield", (x + 1.4, y, z1 + 1.65), (10.4, 9.6, 1.8), bevel=0.3, steps=3)
    part.box("shield", (x - 6.2, y, z1 + 1.9), (1.0, 10.0, 2.2), bevel=0.15)
    part.box("alumina", (x + 1.4, y, z1 + 2.57), (7.4, 7.0, 0.04), bevel=0.0)
    label("NINA-W102", 1.0, (x + 3.8, y, z1 + 2.6), root, -90, "wire_black")
    # Two angled programming connectors at the back.
    for s in (-1, 1):
        tilt = Matrix.Translation((-14.8, s * 11.0, z1 + 1.0)) \
            @ Matrix.Rotation(math.radians(180 - s * 42), 4, "Z")
        part.box("plastic", (0, 0, 0), (2.2, 6.6, 2.0), bevel=0.12, move=tilt)
        for k in range(5):
            for z in (-0.45, 0.55):
                part.box("gold", (2.1, k * 1.27 - 2.54, z), (2.6, 0.4, 0.4), bevel=0.08,
                         move=tilt)

    # Camera holder: a soft black frame around the flex cable, then the camera itself.
    loop = rounded([(20.6, 11.2), (20.6, -11.2), (10.8, -11.2), (10.8, 11.2)], 5.5, 10)
    window = rounded([(18.4, 4.6), (18.4, -4.6), (14.2, -4.6), (14.2, 4.6)], 0.9, 5)
    bm = flat(loop, [window])
    top = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
    bmesh.ops.translate(bm, vec=(0, 0, 3.4),
                        verts=[v for v in top["geom"] if isinstance(v, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    sharp = [e for e in bm.edges if len(e.link_faces) == 2 and e.calc_face_angle(0) > 1.2]
    bmesh.ops.bevel(bm, geom=sharp, offset=1.0, segments=5, profile=0.5, affect="EDGES",
                    clamp_overlap=True)
    part.take(bm, "housing", Matrix.Translation((0, 0, z1 - 0.1)))
    part.box("ceramic", (16.3, 0, z1 + 1.1), (4.4, 8.6, 0.2), bevel=0.05)
    part.box("alumina", (16.3, 0, z1 + 1.35), (3.7, 6.4, 0.2), bevel=0.05)
    part.box("housing", (21.9, 0, z1 + 0.2), (3.4, 7.5, 5.6), bevel=0.5, steps=4)
    eye = Matrix.Translation((23.5, 0, z1 + 0.4)) @ Matrix.Rotation(math.pi / 2, 4, "Y")
    part.lathe("housing", [(2.35, 0), (2.35, 1.0), (2.2, 1.2), (1.95, 1.2), (1.95, 2.0),
                           (1.8, 2.2), (1.2, 2.2), (1.05, 1.7)], eye, 72)
    part.lathe("lens", [(1.1, 1.62), (0.9, 1.8), (0.55, 1.93), (0, 1.98)], eye, 48)
    part.finish(root)
    rng = random.Random(2)
    render('<svg xmlns="http://www.w3.org/2000/svg" width="640" height="370" '
           'viewBox="0 0 6.4 3.7"><rect width="6.4" height="3.7" fill="#f1f0ec"/>'
           + dot_code(rng, 0.5, 0.35, 3.0) + '<text x="3.9" y="1.5" font-size="0.62" '
           'font-family="DejaVu Sans" fill="#111">HM01B0</text><text x="3.9" y="2.5" '
           'font-size="0.5" font-family="DejaVu Sans" fill="#111">A2 1.1</text></svg>',
           "sticker").wait()
    printed_material("sticker", "sticker", 0.55, 0.0)
    for name, at, size in (("Camera sticker", (16.3, 0, z1 + 1.47), (3.6, 6.3)),
                           ("Wifi sticker", (wifi[0] + 0.2, wifi[1], z1 + 2.61), (4.0, 6.6))):
        bm = bmesh.new()
        uv = bm.loops.layers.uv.new("UVMap")
        (a, b), corners = size, ((-1, 1), (-1, -1), (1, -1), (1, 1))
        face = bm.faces.new([bm.verts.new((at[0] + i * a / 2, at[1] + j * b / 2, at[2]))
                             for i, j in corners])
        for loop, (i, j) in zip(face.loops, corners):
            loop[uv].uv = ((1 - j) / 2, (i + 1) / 2)
        sticker = Part(name)
        sticker.take(bm, "sticker")
        sticker.finish(root)


def build_flow_deck(root):
    """Flow deck v2 at the bottom, its sensors looking down."""
    outline = rounded([(10.5, 14), (-10.5, 14), (-10.5, -14), (10.5, -14)], 1.0)
    z0, z1 = -9.1, -8.1
    board = Board("flow", (21, 28), seed=9, inside=lambda x, y: in_polygon(x, y, outline))
    board.traces(110)
    for y in (-10.9, 10.9):
        board.pin_row(y)
    board.chip(6.2, 0, 2.6, 4.9, 0)
    board.chip(-0.6, 0, 6.2, 6.2, 7)
    board.text(-1.0, 13.1, "Flow v2", 1.7)
    board.text(-3.0, -13.1, "bitcraze", 1.7)
    board.text(-9.3, 0, "Rev.C", 1.2, 90)
    for y in (-13.1, 13.1):
        board.keep(-1, y, 14, 1.8)
    board.keep(-9.3, 0, 1.6, 5)
    board.scatter(38)
    board.save()
    board_material("flow")
    plate("Flow deck board", flat(outline), board, z0, z1, root, faces_down=True)

    part = Part("Flow deck parts")
    solder_on(part, board, z0, down=True)
    over = Matrix.Translation((0, 0, z0)) @ Matrix.Rotation(math.pi, 4, "X")
    laser(part, over @ Matrix.Translation((6.2, 0, 0)) @ Matrix.Rotation(math.pi / 2, 4, "Z"))
    part.box("sensor", (-0.6, 0, 0.85), (6.0, 6.0, 1.7), bevel=0.2, move=over)
    eye = over @ Matrix.Translation((-0.6, 0, 1.7))
    part.lathe("chip", [(2.2, 0), (2.2, 0.45), (2.05, 0.6), (1.2, 0.6), (0.9, 0.35)], eye, 56)
    part.lathe("lens", [(0.95, 0.33), (0.6, 0.45), (0, 0.5)], eye, 40)
    for y in (-10.9, 10.9):
        part.box("plastic", (0, y, (z1 - 5.4) / 2), (20, 2.0, 2.7), bevel=0.08)
    part.finish(root)


def led(part, move):
    """A Cree XQ-E High Intensity, from its datasheet's drawing: 1.6 mm square and 0.8 high,
    flat, looking along +z of ``move``. White body on a dark base, the chip a yellow square."""
    part.box("gold", (0, 0, 0.02), (1.5, 1.5, 0.04), bevel=0.0, move=move)
    part.box("ferrite", (0, 0, 0.23), (1.6, 1.6, 0.38), bevel=0.02, move=move)
    part.box("alumina", (0, 0, 0.6), (1.6, 1.6, 0.37), bevel=0.04, move=move)
    part.box("phosphor", (0, 0, 0.785), (0.92, 0.92, 0.03), bevel=0.01, move=move)
    for x in (-0.28, 0.28):                 # the bond wires' ends show through
        part.box("phosphor", (x, -0.56, 0.784), (0.07, 0.22, 0.012), bevel=0.0, move=move)


def spot_lens(root, move):
    """A Carclo 10414, from drawing 60527: a 9.9 mm square of clear polycarbonate with a frosted
    face and four legs, 6 mm high. z = 0 is the board it stands on."""
    half, cut, deep = 4.95, 1.225, 0.3
    side = [(-half, -half), (-cut, -half), (-cut, -half + deep), (cut, -half + deep), (cut, -half)]
    outline = []
    for turn in range(4):                   # a notch in the middle of every side
        for x, y in side:
            for _ in range(turn):
                x, y = -y, x
            outline.append((x, y))
    face = Part("Lower light lens face")
    bm = flat(outline)
    top = bmesh.ops.extrude_face_region(bm, geom=bm.faces[:])
    bmesh.ops.translate(bm, vec=(0, 0, 0.8), verts=[v for v in top["geom"] if isinstance(v, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    face.take(bm, "optic_frosted", move @ Matrix.Translation((0, 0, 5.2)))
    face.finish(root)
    body = Part("Lower light lens")         # hollow over the LED, wider towards the face
    body.lathe("optic", [(0, 2.27), (0.5, 2.2), (0.9, 1.99), (1.18, 1.72), (1.83, 1.0), (2.65, 2.0), (3.45, 3.2),
                         (4.1, 4.4), (4.6, 5.19), (0, 5.19)], move, 72)
    for x in (-4, 4):
        for y in (-4, 4):
            peg = [(0, -0.4), (0.3, -0.33), (0.5, 0.0)] if x == y else [(0, 0.0)]
            body.lathe("optic", [*peg, (0.72, 0.0), (0.9, 5.19), (0, 5.19)], move @ Matrix.Translation((x, y, 0)), 28)
    body.finish(root)


def build_lights(root):
    """Two lights of our own: one ahead beside the camera, one down behind the Flow deck."""
    # Ahead: an upright board. On its picture x is the drone's y, and y is up.
    outline = rounded([(3, 2.5), (-3, 2.5), (-3, -2.5), (3, -2.5)], 0.5)
    board = Board("lamp", (6, 5), seed=3, inside=lambda x, y: in_polygon(x, y, outline))
    board.traces(14)
    board.rect("tin", 0, 0, 1.9, 1.9)
    board.keep(0, 0, 2.2, 2.2)
    for x in (-0.9, 0.9):
        board.rect("tin", x, -1.8, 0.95, 0.95, r=0.45)
    board.keep(0, -1.8, 3.0, 1.2)
    board.passive(2.2, 0.0, 90, 1.0, 0.5, 0.5, "C")
    board.passive(-2.2, 0.0, 90, 1.0, 0.5, 0.35, "R")
    board.save()
    board_material("lamp")
    stand = Matrix(((0, 0, 1, 21.6), (1, 0, 0, 9.5), (0, 1, 0, 0), (0, 0, 0, 1)))
    place = Matrix.Translation(stand.translation * S) @ stand.to_3x3().to_4x4()
    plate("Front light board", flat(outline), board, -0.8, 0, root).matrix_local = place
    small = Part("Front light small parts")
    solder_on(small, board, 0)
    small.finish(root).matrix_local = place

    part = Part("Front light parts")
    led(part, stand)
    for x in (-0.9, 0.9):
        part.lathe("solder_dome", [(0.42, 0), (0.34, 0.2), (0.17, 0.33), (0, 0.37)],
                   stand @ Matrix.Translation((x, -1.8, 0)), 20)
    # The hood keeps its light off the propellers: a roof and two cheeks.
    part.box("plastic", (22.4, 9.5, 2.75), (3.2, 7.0, 0.5), bevel=0.15)
    for y in (6.25, 12.75):
        part.box("plastic", (21.8, y, 0.4), (2.0, 0.5, 4.6), bevel=0.15)
    # A bracket on the camera's holder carries it.
    part.box("plastic", (20.3, 9.3, -0.45), (1.0, 4.4, 3.6), bevel=0.25)
    part.box("plastic", (18.2, 8.3, -0.95), (4.0, 3.0, 0.7), bevel=0.2)
    for x, colour, low in ((-0.9, "black", 0.0), (0.9, "red", 0.75)):
        part.tube(f"wire_{colour}", [(21.9, 9.5 + x, -1.8), (22.5, 9.8 + x, -3.0), (20.6, 11.9 + low * 0.6, -3.7),
                                     (16.0, 12.9 + low * 0.5, -3.3 + low), (11.0, 12.7 + low * 0.3, -2.4 + low),
                                     (8.0, 12.3, -2.0 + low)], 0.26)
    part.finish(root)

    # Down: a thin board right under the AI-deck, so the lens stays clear of the ground.
    cx, half = -16.1, 5.2
    outline = rounded([(cx + half, half), (cx - half, half), (cx - half, -half), (cx + half, -half)], 0.8)
    z0, z1 = -6.05, -5.45
    board = Board("spot", (2 * half, 2 * half), (cx, 0), seed=8, inside=lambda x, y: in_polygon(x, y, outline))
    board.traces(34)
    board.rect("tin", cx, 0, 1.9, 1.9)
    board.keep(cx, 0, 4.2, 4.2)
    for x in (-4, 4):
        for y in (-4, 4):
            board.ring(cx + x, y, 0.75, 0.55)
            board.keep(cx + x, y, 2.0, 2.0)
    board.chip(cx, -3.4, 2.9, 1.6, 0)       # drives both lights
    pads = [(cx + x, 4.4) for x in (-1.8, -0.6, 0.6, 1.8)]
    for x, y in pads:
        board.rect("tin", x, y, 0.8, 0.9, r=0.2)
    board.keep(cx, 4.4, 4.6, 1.2)
    board.scatter(9)
    board.save()
    board_material("spot")
    plate("Lower light board", flat(outline), board, z0, z1, root, faces_down=True)
    part = Part("Lower light parts")
    solder_on(part, board, z0, down=True)
    over = Matrix.Translation((cx, 0, z0)) @ Matrix.Rotation(math.pi, 4, "X")
    led(part, over)
    part.box("chip", (0, -3.4, 0.5), (2.9, 1.6, 0.95), bevel=0.06, move=over)
    for x in (-0.95, 0, 0.95):
        for y in (-4.35, -2.45):
            part.box("tin", (x, y, 0.12), (0.4, 0.5, 0.16), bevel=0.04, move=over)
    for k, (x, y) in enumerate(pads):       # two to the front light, two to the battery's pins
        part.lathe("solder_dome", [(0.36, 0), (0.3, 0.18), (0.15, 0.3), (0, 0.33)],
                   Matrix.Translation((x, -y, z0)) @ Matrix.Rotation(math.pi, 4, "X"), 20)
        part.tube("wire_red" if k % 2 else "wire_black",
                  [(x, -y, z0 - 0.2), (x + 0.2, -y - 1.0, z0 - 0.35), (x + 1.4, -7.4 - 0.25 * k, -5.95),
                   (-11.6 + 0.6 * k, -8.6 - 0.2 * k, -5.85), (-9.6 + 0.6 * k, -9.7, -5.8)], 0.24)
    part.finish(root)
    spot_lens(root, over)


# ---- studio ------------------------------------------------------------------ #
def aim(thing, target):
    thing.rotation_euler = (Vector(target) - thing.location).to_track_quat("-Z", "Y").to_euler()


def softbox(name, at, target, size, power, colour, where):
    lamp = bpy.data.lights.new(name, "AREA")
    lamp.shape, (lamp.size, lamp.size_y) = "RECTANGLE", size
    lamp.energy, lamp.color = power, colour
    thing = bpy.data.objects.new(name, lamp)
    thing.location = at
    aim(thing, target)
    where.objects.link(thing)
    return thing


def studio(scene):
    room = bpy.data.collections.new("Studio")
    scene.collection.children.link(room)

    # A floor that curves up into the backdrop.
    bm = bmesh.new()
    path = [(60, 0)] + [(-34 - 16 * math.sin(a), 16 - 16 * math.cos(a)) for a in
                        (math.pi / 2 * k / 24 for k in range(25))] + [(-50, 70)]
    rows = [[bm.verts.new((x, y, z)) for y in (-110, 110)] for x, z in path]
    for a, b in zip(rows, rows[1:]):
        bm.faces.new((a[0], a[1], b[1], b[0])).smooth = True
    mesh = bpy.data.meshes.new("Backdrop")
    bm.to_mesh(mesh)
    bm.free()
    floor = material("backdrop", (0.15, 0.158, 0.172), 0.40, bump=(1.6, 0.05, 9))
    mesh.materials.append(floor)
    drop = bpy.data.objects.new("Backdrop", mesh)
    drop.location.z = FLOOR * S
    drop.rotation_euler.z = math.radians(-20)
    room.objects.link(drop)

    softbox("Key", (6, -20, 21), (0, 0, 0), (14, 14), 6800, (1.0, 0.95, 0.88), room)
    softbox("Rim", (-22, 9, 13), (0, 0, 0.5), (5, 24), 4600, (0.72, 0.85, 1.0), room)
    softbox("Side", (10, 24, 9), (0, 0, 0), (9, 16), 2600, (0.85, 0.92, 1.0), room)
    softbox("Front", (26, -4, 4), (0, 0, -0.3), (14, 7), 2600, (1.0, 0.97, 0.93), room)
    softbox("Backdrop glow", (-20, 14, 10), (-46, 34, 14), (16, 16), 3200,
            (0.62, 0.76, 1.0), room)

    world = bpy.data.worlds.new("Studio")
    scene.world = world
    world.use_nodes = True
    back = world.node_tree.nodes["Background"]
    back.inputs["Color"].default_value = (0.35, 0.42, 0.55, 1)
    back.inputs["Strength"].default_value = 0.22

    for name, at, target, lens, stop, focus in (
            ("Hero", (27.0, -9.8, 12.6), (0.0, 0.0, 0.1), 80, 13.0, (1.9, -0.6, 0.6)),
            ("Close-up", (14.6, 6.0, 5.8), (0.6, 0.0, 0.35), 90, 14.0, (2.1, -0.3, 0.4)),
            ("Below", (15.0, 7.5, -13.5), (0.4, 0.0, 0.0), 70, 16.0, (1.4, 0, -0.9)),
            ("Top", (6.0, -2.0, 27), (0.3, 0, 0.6), 70, 16.0, (0, 0, 1.6))):
        lens_data = bpy.data.cameras.new(name)
        lens_data.lens = lens
        lens_data.dof.use_dof = True
        lens_data.dof.aperture_fstop = stop / 10    # the model is ten times life size
        eye = bpy.data.objects.new(name, lens_data)
        eye.location = at
        aim(eye, target)
        lens_data.dof.focus_distance = (Vector(focus) - eye.location).length
        room.objects.link(eye)
    scene.camera = bpy.data.objects["Hero"]


def settings(scene):
    scene.render.engine = "CYCLES"
    scene.cycles.device = "GPU"
    scene.cycles.samples = 384
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 16
    scene.cycles.transmission_bounces = 14
    scene.cycles.transparent_max_bounces = 16
    scene.cycles.sample_clamp_indirect = 6
    scene.render.resolution_x, scene.render.resolution_y = 2400, 1600
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"


def use_graphics_card():
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    prefs.get_devices()
    for device in prefs.devices:
        device.use = device.type == "OPTIX"


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = "Drone"
    make_materials()
    back = Board("back", (76, 76), seed=17)
    back.traces(420)
    for y in (-10.9, 10.9):
        back.pin_row(y)
    back.save()
    board_material("back")

    drone = bpy.data.collections.new("Drone")
    scene.collection.children.link(drone)
    root = bpy.data.objects.new("Drone", None)
    root.empty_display_size = 0.5
    drone.objects.link(root)
    for build in (build_frame, build_holder, build_battery, build_mounts, build_propellers,
                  build_depth_deck, build_ai_deck, build_flow_deck,
                  build_depth_under, build_lights):
        build(root)
    studio(scene)
    settings(scene)
    for svg in (HERE / "textures").glob("*.svg"):
        svg.unlink()
    bpy.ops.file.pack_all()
    bpy.ops.wm.save_as_mainfile(filepath=str(HERE / "drone.blend"), compress=True)

    words = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if words:
        use_graphics_card()
        folder, *cameras = words[1:] or [str(HERE)]
        scene.cycles.samples = 96
        scene.render.resolution_percentage = 60
        for name in cameras or ["Hero"]:
            scene.camera = bpy.data.objects[name]
            scene.render.filepath = f"{folder}/{name}.png"
            bpy.ops.render.render(write_still=True)


main()
