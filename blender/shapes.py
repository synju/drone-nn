"""What build_drone.py builds with: materials, shapes, circuit boards, lights and the studio.

Sizes are in millimetres here and 1 Blender unit = 10 mm there.
"""

import math
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = Path(__file__).resolve().parent
S = 0.1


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
    """A circuit board: ``board``'s picture on both faces."""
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
            loop[uv].uv = (x - cx) / w + 0.5, (y - cy) / h + 0.5
    bm.transform(Matrix.Scale(S, 4))
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    for mat in (f"pcb_{board.name}", f"pcb_{board.name}", "edge"):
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


def zones(part, move):
    """A VL53L5CX: 6.4 x 3.0 x 1.5 mm, looking along +z of ``move``. The light leaves by the
    small window and comes back through the lens in the big one."""
    part.box("chip", (0, 0, 0.72), (6.4, 3.0, 1.44), bevel=0.08, move=move)
    part.box("window", (-2.0, 0, 1.46), (1.2, 1.5, 0.08), bevel=0.03, move=move)
    part.box("pit", (1.35, 0, 1.45), (2.3, 2.1, 0.04), bevel=0.0, move=move)
    part.lathe("lens", [(0.85, 1.45), (0.7, 1.52), (0.4, 1.57), (0, 1.59)],
               move @ Matrix.Translation((1.35, 0, 0)), 40)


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
    path = [(200, 0)] + [(-100 - 16 * math.sin(a), 16 - 16 * math.cos(a)) for a in
                        (math.pi / 2 * k / 24 for k in range(25))] + [(-116, 160)]
    rows = [[bm.verts.new((x, y, z)) for y in (-300, 300)] for x, z in path]
    for a, b in zip(rows, rows[1:]):
        bm.faces.new((a[0], a[1], b[1], b[0])).smooth = True
    mesh = bpy.data.meshes.new("Backdrop")
    bm.to_mesh(mesh)
    bm.free()
    floor = material("backdrop", (0.15, 0.158, 0.172), 0.40, bump=(1.6, 0.05, 9))
    mesh.materials.append(floor)
    drop = bpy.data.objects.new("Backdrop", mesh)
    drop.location.z = -97 * S
    drop.rotation_euler.z = math.radians(-20)
    room.objects.link(drop)

    softbox("Key", (20, -62, 64), (0, 0, 0), (44, 44), 60000, (1.0, 0.95, 0.88), room)
    softbox("Rim", (-68, 28, 40), (0, 0, 0.5), (16, 74), 42000, (0.72, 0.85, 1.0), room)
    softbox("Side", (30, 74, 28), (0, 0, 0), (28, 50), 24000, (0.85, 0.92, 1.0), room)
    softbox("Front", (80, -12, 14), (0, 0, -0.3), (44, 22), 24000, (1.0, 0.97, 0.93), room)
    softbox("Backdrop glow", (-60, 44, 30), (-112, 100, 40), (50, 50), 24000,
            (0.62, 0.76, 1.0), room)

    world = bpy.data.worlds.new("Studio")
    scene.world = world
    world.use_nodes = True
    back = world.node_tree.nodes["Background"]
    back.inputs["Color"].default_value = (0.35, 0.42, 0.55, 1)
    back.inputs["Strength"].default_value = 0.22

    for name, at, target, lens in (
            ("Hero", (62, -34, 34), (0.6, 0, 1.2), 62), ("Back", (-56, 42, 30), (-1, 0, 1.0), 62),
            ("Below", (40, 26, -7.0), (0, 0, -3.0), 60), ("Top", (6, -4, 74), (0.8, 0, 0), 85),
            ("Close-up", (34, -13, 13), (5.5, -0.8, 3.2), 85), ("Side", (1, -70, 2), (0.5, 0, 0.4), 85)):
        lens_data = bpy.data.cameras.new(name)
        lens_data.lens = lens
        eye = bpy.data.objects.new(name, lens_data)
        eye.location = at
        aim(eye, target)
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


