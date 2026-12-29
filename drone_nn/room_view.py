"""Draws a room from rooms.py with live light: windows, lamps, and sun with shadows.

Far simpler than the Play tab's view, whose soft light takes half a minute a
room: here light does not bounce, it only adds an even glow. eyes.py uses it for what the drones'
cameras see. Everything in the room is drawn in one go by the graphics card.
"""

from __future__ import annotations

import ctypes
import io
import math
import time
from types import SimpleNamespace

import mujoco
import numpy as np
from mujoco.gl_context import GLContext                 # before OpenGL: it picks EGL
from OpenGL import GL as gl
from PIL import Image

from . import dress, heads
from . import hardware as hw
from .mapped import rainbow
from . import rooms                                     # noqa: F401  finds the library
from .room_light import sensed

import conditions                                       # noqa: E402
import layouts                                          # noqa: E402
import plan                                             # noqa: E402
import sketch                                           # noqa: E402
import views                                            # noqa: E402

LIGHTS, YARD_LIGHTS = 16, 10           # that light a room, and outside
WITHIN, BEYOND = 2.0, 10.0           # how many times brighter than the rooms it looks outside, seen from inside and from outside, at most: eyes even it out
SCREENS, AREAS = 16, 8               # walls between rooms, and rooms, with the garage and the shed
BEAMS = 32                          # lights of drones, two each
BEAM = np.array((1.03, 1.0, 0.92))  # their colour
AROUND = np.array([(1, 0, 0), (1, 0.4, 0), (1, -0.4, 0), (1, 0, 0.4), (1, 0, -0.4)])     # rays that feel how far one shines
SHADOW = 4096
SAMPLES = 4
NEAR, FAR = 0.01, 60.0
WIDE = 1.24                         # drawn this much wider than a drone's lens sees: its bent corners
MAP_BLUE = 6.0                      # m from a drone, where the points of its map are blue; the same in the engine's cloud.h
SENSED = 320                        # pixels of its camera, from top to bottom
GREY = 0.16                         # how bright the middle of a picture comes out
FULL_SIGHT, DARKER = 30.0, 0.45     # lux from which that is so; in less light, how much darker it is per halving (0 to 1), by eye
SHINE = 0.5                         # how much light a room's surfaces give back, on average
WORDS = {"scan": ("texture", "size", "tint", "saturation", "value", "bump", "metal", "rough", "turn"),
         "plain": ("name", "colour", "rough", "metal", "bump", "grain", "glow"),
         "paint": ("name", "colour", "rough"), "glass": ("name", "tint", "rough", "dirt"),
         "art": ("name", "svg", "width", "rough", "glow"), "cardboard": ("shade",), "leaf": ("name", "colour", "other", "rough")}
COMMAND = np.dtype([("count", "u4"), ("times", "u4"), ("first", "u4"), ("row", "u4")])
SWEEPING = 45.0                     # rad/s at which blades are drawn turning: any faster and they seem to stand still
SMALL_BALL = 0.6                    # the spot after a target, beside the target itself
ROW = 32                            # numbers per drawn thing, 8 groups of 4 (see VERTEX)

VERTEX = """#version 430
layout(location = 0) in vec3 place;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 skin;
layout(location = 3) in vec4 rowX;      // where it is
layout(location = 4) in vec4 rowY;
layout(location = 5) in vec4 rowZ;
layout(location = 6) in vec4 colour;    // and how solid
layout(location = 7) in vec4 look;      // roughness, metal, glow (less than 0: of a lamp in the room), picture (-1: none)
layout(location = 8) in vec4 lay;       // copies per metre, turned, saturation, grain (-2: has its own places)
layout(location = 9) in vec4 size;      // of a box, metres
layout(location = 10) in vec4 shift;
uniform mat4 camera;
out vec3 world, face;
out vec2 uv;
flat out vec4 paint, how;
flat out float vivid;
void main() {
    vec4 p = vec4(place, 1);
    world = vec3(dot(rowX, p), dot(rowY, p), dot(rowZ, p));
    mat3 turn = transpose(mat3(rowX.xyz, rowY.xyz, rowZ.xyz));
    face = transpose(inverse(turn)) * normal;
    uv = skin;
    if (lay.w > -1.5) {                 // laid on from the side it faces, as kit.py does
        vec3 q = place * size.xyz + shift.xyz, n = abs(normal);
        int axis = n.x >= n.y ? (n.x >= n.z ? 0 : 2) : (n.y >= n.z ? 1 : 2);
        int a = axis == 0 ? 1 : 0, b = axis == 2 ? 1 : 2;
        uv = int(round(lay.w)) == b ? vec2(q[b], q[a]) : vec2(q[a], q[b]);
    }
    uv *= lay.x;
    if (lay.y > 0.5) uv = vec2(-uv.y, uv.x);
    paint = colour; how = look; vivid = lay.z;
    gl_Position = camera * vec4(world, 1);
}"""

FAR_AWAY = """#version 430
in vec2 uv;                             // what is beyond the plot: a round photo on a dome, see views.py
uniform sampler2DArray skies;
uniform mat4 back;                      // from the picture to the world
uniform vec3 eye, middle, bright;
uniform float layer, heading, dome, ground, most;
out vec4 result;
void main() {
    vec4 q = back * vec4(uv * 2.0 - 1.0, 0.5, 1);
    vec3 d = normalize(q.xyz / q.w - eye), o = eye - middle;
    float b = dot(o, d), t = -b + sqrt(max(b * b - dot(o, o) + dome * dome, 0.0));
    if (d.z < -0.001) t = min(t, (ground - eye.z) / d.z);
    vec3 way = normalize(o + d * t);
    vec2 p = vec2(heading - atan(way.y, way.x) / 6.2831853, 0.5 - asin(clamp(way.z, -1.0, 1.0)) / 3.1415927), dx = dFdx(p), dy = dFdy(p);
    dx.x -= floor(dx.x + 0.5); dy.x -= floor(dy.x + 0.5);      // no seam where the photo starts again
    result = vec4(min(textureGrad(skies, vec3(p, layer), dx, dy).rgb * bright, vec3(most)), 1);
}"""

FRAGMENT = """#version 430
in vec3 world, face;
in vec2 uv;
flat in vec4 paint, how;
flat in float vivid;
uniform sampler2DArray pictures;
uniform sampler2DShadow shadow;
uniform mat4 sunView;
uniform vec3 eye, sunWay, sunLight, glow;
uniform vec4 lampAt[26], lampWay[26], lampLight[26];   // way.w: 1 for a window, 0 for a lamp, -1 for one outside
uniform int lamps;
uniform vec4 wallAt[16], wallHole[16];  // between rooms: 0 for one across y and 1 across x, where, from, to; its doorway: from, to, height
uniform int walls;
uniform vec4 areaBox[8];                // the rooms, and how much light there is all over each; then the garage and the shed
uniform vec3 areaGlow[8];
uniform vec2 areaTop[8];                // how high each is at its walls, and under its ridge
uniform int areas, inside;              // how many there are, and how many of them are in the building
uniform vec3 outdoors;                  // and all over outside
uniform vec4 beamAt[32], beamWay[32], beamLight[32], beamEdge[32];  // of drones: how far, how focused; colour, how near; its edge
uniform int beams;
uniform float outer;                    // how many times stronger the sun is outside, see conditions.py
uniform float most, bulb, small;        // how much of their light the room's lamps give now, and small things that glow
out vec4 result;
const float PI = 3.14159265;

vec3 shine(vec3 n, vec3 v, vec3 l, vec3 base, vec3 mirror, float rough) {
    vec3 h = normalize(l + v);
    float a = rough * rough, nl = max(dot(n, l), 0.0), nv = max(dot(n, v), 0.02), nh = max(dot(n, h), 0.0);
    float d = nh * nh * (a * a - 1.0) + 1.0, k = a / 2.0;
    float spread = a * a / (PI * d * d) / (4.0 * mix(nl, 1.0, k) * mix(nv, 1.0, k));
    return (base / PI + (mirror + (1.0 - mirror) * pow(1.0 - max(dot(h, v), 0.0), 5.0)) * spread) * nl;
}

bool walled(vec3 from) {                // is there a wall between here and there?
    for (int k = 0; k < walls; k++) {
        int across = wallAt[k].x < 0.5 ? 1 : 0;
        float a = world[across] - wallAt[k].y, b = from[across] - wallAt[k].y;
        if (a * b >= 0.0) continue;
        vec3 p = mix(world, from, a / (a - b));
        float s = p[1 - across];
        if (s > wallAt[k].z && s < wallAt[k].w && !(s > wallHole[k].x && s < wallHole[k].y && p.z < wallHole[k].z)) return true;
    }
    return false;
}

void main() {
    vec3 colour = paint.rgb, around = glow;
    bool out_ = areas > 0, open_ = out_;   // do the room's lamps not reach it? Is it not in the garage or the shed either?
    if (out_) around = outdoors;
    for (int k = 0; k < areas; k++) {
        bool under = world.z < areaTop[k].x || (world.z < areaTop[k].y && (normalize(face).z * sign(dot(face, eye - world)) < 0.3));      // or the underside of its roof
        if (under && world.x > areaBox[k].x && world.y > areaBox[k].y && world.x < areaBox[k].z && world.y < areaBox[k].w) { around = areaGlow[k]; out_ = k >= inside; open_ = false; break; }
    }
    if (how.w >= 0) {
        vec3 seen = texture(pictures, vec3(uv, how.w)).rgb;
        colour *= max(mix(vec3(dot(seen, vec3(0.21, 0.72, 0.07))), seen, vivid), 0.0);
    }
    vec3 v = normalize(eye - world), n = normalize(face);
    if (dot(n, v) < 0) n = -n;
    float rough = clamp(how.x, 0.15, 1.0);
    vec3 base = colour * (1.0 - how.y), mirror = mix(vec3(0.04), colour, how.y);
    vec3 light = (base / PI + mirror * 0.25) * around * (0.8 + 0.2 * n.z) + (how.z < 0.0 ? -how.z * bulb : how.z * small) * paint.rgb;
    for (int k = 0; k < lamps; k++) {
        if (lampWay[k].w < -0.5 ? !open_ : out_) continue;
        vec3 to = lampAt[k].xyz - world;
        float far = max(dot(to, to), 0.02);
        vec3 l = to / sqrt(far);
        float from = lampWay[k].w > 0.5 ? max(dot(-l, lampWay[k].xyz), 0.0) : step(-0.03 - lampAt[k].w, dot(-to, lampWay[k].xyz));      // not through the wall it is on, that far behind it
       
        if (from > 0.0 && (open_ || !walled(lampAt[k].xyz))) light += shine(n, v, l, base, mirror, max(rough, 0.3)) * lampLight[k].rgb * from / far;
    }
    for (int k = 0; k < beams; k++) {
        vec3 to = beamAt[k].xyz - world;
        float far = length(to);
        vec3 l = to / far;
        float ahead = dot(-l, beamWay[k].xyz);
        if (ahead < beamEdge[k].x || far < beamLight[k].w) continue;
        float part = pow(ahead, beamWay[k].w) * smoothstep(beamEdge[k].x, beamEdge[k].y, ahead) * (1.0 - smoothstep(beamAt[k].w, beamAt[k].w + 0.3, far));
        light += shine(n, v, l, base, mirror, max(rough, 0.3)) * beamLight[k].rgb * part / (far * far);
    }
    if (sunLight.r > 0 && dot(n, sunWay) < 0) {
        vec4 s = sunView * vec4(world + n * 0.012, 1);
        vec3 at = s.xyz * 0.5 + 0.5;
        float lit = 0;
        for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++)
            lit += texture(shadow, vec3(at.xy + vec2(x, y) / textureSize(shadow, 0), at.z - 0.0006)) / 9;
        if (any(lessThan(at.xy, vec2(0))) || any(greaterThan(at.xy, vec2(1)))) lit = 1;      // far from the building
        light += lit * shine(n, v, -sunWay, base, mirror, rough) * sunLight * (out_ ? outer : 1.0);
    }
    result = vec4(min(light, vec3(most)), paint.a);
}"""

# A droid's head: all of it in pictures of its own.
WORN = (FRAGMENT.replace("uniform sampler2DArray pictures;", "uniform sampler2D glowing, colours, surface; uniform float shining;")
        .replace("how.w >= 0", "how.w < -1.5").replace("texture(pictures, vec3(uv, how.w))", "texture(colours, uv)")
        .replace("clamp(how.x, 0.15, 1.0);", "clamp(how.x, 0.15, 1.0), metal = how.y;\n    if (how.w < -1.5) { vec4 s = texture(surface, uv); rough = clamp(s.g, 0.15, 1.0); metal = s.b; }")
        .replace("1.0 - how.y", "1.0 - metal").replace("colour, how.y)", "colour, metal)")
        .replace("(how.z < 0.0 ? -how.z * bulb : how.z * small) * paint.rgb;", "(how.w < -1.5 ? texture(glowing, uv).rgb * shining : vec3(0));"))

BLANK = """#version 430
void main() {}"""

OVER = """#version 430
out vec2 uv;
void main() {
    uv = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    gl_Position = vec4(uv * 2 - 1, 0, 1);
}"""

DEVELOP = """#version 430
in vec2 uv;
uniform sampler2D film;
uniform float exposure;
out vec4 result;
void main() {
    vec3 c = texture(film, uv).rgb * exposure;
    c = clamp(c * (2.51 * c + 0.03) / (c * (2.43 * c + 0.59) + 0.14), 0.0, 1.0);
    result = vec4(mix(12.92 * c, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c)), 1.0);
}"""


# What a drone's camera makes of it, at the sensor's own size: as LENS in eyes.py, and the noise of
# eye_pictures in hardware.py. The nice view has the same in flying/shaders/lens.frag.
SENSE = """#version 430
in vec2 uv;
uniform sampler2D film;
uniform vec3 spin;                      // of the camera about its right, up and back, rad/s
uniform vec4 lens;                      // half the view, bend, seconds to read all rows, seconds of light
uniform vec3 soft;                      // how soft the lens is, in pixels: from, over; how much its columns differ
uniform vec4 noise;                     // electrons in a full pixel, squared ones before and after amplifying, rounding
uniform float wide, gain, more;         // exposure, and how much of it is amplifying
uniform int turn;                       // which picture this is, for its own grain
uniform float shape;                    // how much wider the picture is than high
uniform bool colour;                    // behind every four pixels one sees red, two green and one blue
out vec4 result;
float dice(vec2 p, int n) {
    uvec3 q = uvec3(uint(p.x), uint(p.y), uint(n)) * 1664525u + 1013904223u;
    q.x += q.y * q.z; q.y += q.z * q.x; q.z += q.x * q.y; q ^= q >> 16u; q.x += q.y * q.z; q.y += q.z * q.x;
    return float(q.y >> 8u) / 16777216.0;
}
float grain(vec2 p) { return dice(p, turn) + dice(p + 400.0, turn) - 1.0; }
void main() {
    vec3 sum = vec3(0.0);
    vec2 pixel = floor(gl_FragCoord.xy), much = vec2(shape, 1.0);
    for (int k = 0; k < 9; k++) {
        vec2 part = vec2(mod(float(k) * 4.0 + 0.5, 9.0), float(k) + 0.5) / 9.0;
        vec2 p = (pixel - soft.x + part * soft.y) / 160.0 - much;
        p *= 1.0 + lens.y * dot(p, p);
        vec3 d = vec3(p * lens.x, -1.0);
        float late = -uv.y * lens.z + (float(k) / 8.0 - 1.0) * lens.w;
        d += late * cross(spin, d);
        vec3 light = textureLod(film, d.xy / -d.z / (lens.x * wide * much) * 0.5 + 0.5, 0.0).rgb;
        sum += min((colour ? light : vec3(dot(light, vec3(0.299, 0.587, 0.114)))) * gain, 4.0);
    }
    vec2 o = (uv * 2.0 - 1.0) * much * lens.x;
    vec3 v = min(sum / 9.0 * pow(1.0 + dot(o, o), -0.9), 1.0);
    float before = min(exp2(floor(log2(more))), 8.0), share = more / noise.x, dark = noise.y + noise.z / (before * before);
    vec3 grains = vec3(grain(pixel)), part = vec3(1.0);
    if (colour) { grains.y = grain(pixel + vec2(800.0, 0.0)); grains.z = grain(pixel + vec2(0.0, 800.0)); part = vec3(0.25, 0.5, 0.25); }
    float line = dice(vec2(pixel.x, 1900.0), 1) - 0.5;
    v += grains * 2.449 * sqrt((v * share + dark * share * share + noise.w) / part) + line * soft.z * more;
    result = vec4(pow(clamp(v, 0.0, 1.0), vec3(1.0 / 2.2)), 1.0);
}"""

# The points of a drone's 3D map, in the room. A little in front of where they are, as they are not exact.
DOT = """#version 430
layout(location = 0) in vec3 place;
layout(location = 1) in vec3 colour;
uniform mat4 camera;
uniform vec3 eye;
uniform float large;                    // pixels across for one that is a metre away
out vec3 tint;
void main() {
    vec3 to = eye - place;
    float far = max(length(to), 1e-3);
    gl_Position = camera * vec4(place + to / far * min(0.04 + 0.004 * far, 0.5 * far), 1.0);
    gl_PointSize = clamp(large / far, 3.0, 24.0);
    tint = colour;
}"""
DOTTED = """#version 430
in vec3 tint;
uniform float bright;
out vec4 result;
void main() {
    vec2 at = gl_PointCoord * 2.0 - 1.0;
    if (dot(at, at) > 1.0) discard;
    result = vec4(tint * bright, 1.0);
}"""


def _program(vertex, fragment):
    made = gl.glCreateProgram()
    for kind, text in ((gl.GL_VERTEX_SHADER, vertex), (gl.GL_FRAGMENT_SHADER, fragment)):
        shader = gl.glCreateShader(kind)
        gl.glShaderSource(shader, text)
        gl.glCompileShader(shader)
        if not gl.glGetShaderiv(shader, gl.GL_COMPILE_STATUS):
            raise RuntimeError(gl.glGetShaderInfoLog(shader))
        gl.glAttachShader(made, shader)
    gl.glLinkProgram(made)
    if not gl.glGetProgramiv(made, gl.GL_LINK_STATUS):
        raise RuntimeError(gl.glGetProgramInfoLog(made))
    return made


def _send(buffer, data):
    gl.glBindBuffer(gl.GL_ARRAY_BUFFER, buffer)
    gl.glBufferData(gl.GL_ARRAY_BUFFER, data.nbytes, data, gl.GL_DYNAMIC_DRAW)


def _make_shadow(side, kind):
    """(picture, where to draw it) for the sun's shadows."""
    shadow, film = gl.glGenTextures(1), gl.glGenFramebuffers(1)
    gl.glBindTexture(gl.GL_TEXTURE_2D, shadow)
    gl.glTexStorage2D(gl.GL_TEXTURE_2D, 1, kind, side, side)
    for name, value in ((gl.GL_TEXTURE_MIN_FILTER, gl.GL_LINEAR), (gl.GL_TEXTURE_MAG_FILTER, gl.GL_LINEAR),
                        (gl.GL_TEXTURE_WRAP_S, gl.GL_CLAMP_TO_EDGE), (gl.GL_TEXTURE_WRAP_T, gl.GL_CLAMP_TO_EDGE),
                        (gl.GL_TEXTURE_COMPARE_MODE, gl.GL_COMPARE_REF_TO_TEXTURE), (gl.GL_TEXTURE_COMPARE_FUNC, gl.GL_LEQUAL)):
        gl.glTexParameteri(gl.GL_TEXTURE_2D, name, value)
    gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, film)
    gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_TEXTURE_2D, shadow, 0)
    gl.glDrawBuffer(gl.GL_NONE)
    return shadow, film


class _Batch:
    """Things drawn together: their corners (its own, or a buffer shared with others), a row
    of numbers for each, and the orders."""

    def __init__(self, corners=None):
        self.vao = gl.glGenVertexArrays(1)
        self.rows, self.orders = gl.glGenBuffers(2)
        self.corners = gl.glGenBuffers(1) if corners is None else corners
        self.solid = self.clear = 0
        gl.glBindVertexArray(self.vao)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.corners)
        for n, (many, start) in enumerate(((3, 0), (3, 12), (2, 24))):
            gl.glEnableVertexAttribArray(n)
            gl.glVertexAttribPointer(n, many, gl.GL_FLOAT, False, 32, ctypes.c_void_p(start))
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.rows)
        for n in range(ROW // 4):
            gl.glEnableVertexAttribArray(3 + n)
            gl.glVertexAttribPointer(3 + n, 4, gl.GL_FLOAT, False, 4 * ROW, ctypes.c_void_p(16 * n))
            gl.glVertexAttribDivisor(3 + n, 1)

    def fill(self, rows, ranges, corners=None):
        """ranges: (first corner, how many) for each row."""
        orders = np.zeros(len(rows), COMMAND)
        orders["first"], orders["count"] = np.array(ranges, np.uint32).reshape(-1, 2).T
        orders["times"], orders["row"] = 1, np.arange(len(rows))
        see_through = rows[:, 15] < 1
        self.solid, self.clear = int((~see_through).sum()), int(see_through.sum())
        orders = self.all = np.concatenate((orders[~see_through], orders[see_through]))
        _send(self.orders, orders)
        self.move(rows)
        if corners is not None:
            _send(self.corners, corners.astype(np.float32))

    def move(self, rows):
        """The same things, somewhere else."""
        _send(self.rows, rows.astype(np.float32))

    def draw(self, see_through=False):
        many = self.clear if see_through else self.solid
        if many:
            gl.glBindVertexArray(self.vao)
            gl.glBindBuffer(gl.GL_DRAW_INDIRECT_BUFFER, self.orders)
            gl.glMultiDrawArraysIndirect(gl.GL_TRIANGLES, ctypes.c_void_p(COMMAND.itemsize * self.solid if see_through else 0), many, 0)


def _row(place, colour, solid=1.0, rough=0.5, metal=0.0, glow=0.0, picture=-1, copies=1.0, turned=False, vivid=1.0,
         size=(1, 1, 1), grain=(0, 0, 0, -2)):
    return [*np.ravel(place), *colour, solid, rough, metal, glow, picture, copies, turned, vivid, grain[3], *size, 0, *grain[:3], 0]


def _material(recipe, pictures):
    """What _row needs to know, from what kit.py made a material of."""
    kind, args, more = recipe
    w = {**dict(zip(WORDS[kind], args)), **more}
    if kind == "scan":
        value = w.get("value", 1.0)
        return {"colour": [value * c for c in w.get("tint") or (1, 1, 1)], "rough": w.get("rough") or 0.7, "metal": w.get("metal", 0.0),
                "picture": pictures[w["texture"]], "copies": 1 / w.get("size", 1.0), "turned": w.get("turn", False), "vivid": w.get("saturation", 1.0)}
    if kind == "art":
        return {"colour": (1, 1, 1), "rough": w.get("rough", 0.6), "glow": w.get("glow", 0.0), "picture": pictures.get(w["name"], -1)}
    if kind == "cardboard":
        return {"colour": [w.get("shade", 1.0) * c for c in (0.36, 0.227, 0.12)], "rough": 0.85}
    if kind == "glass":
        tint = w.get("tint", (1, 1, 1))
        return {"colour": tint, "rough": 0.15, "solid": 0.12 + 0.3 * w.get("dirt", 0.0) if min(tint) > 0.85 else 0.55}
    if kind == "leaf":
        return {"colour": [(a + b) / 2 for a, b in zip(w["colour"], w["other"])], "rough": w.get("rough", 0.5)}
    dust = 0.35 * w.get("grime", 0.0)             # of the road, on cars: here the same all over
    return {"colour": [c + (d - c) * dust for c, d in zip(w["colour"], (0.27, 0.21, 0.15))], "rough": max(w.get("rough", 0.5), dust * 2), "metal": w.get("metal", 0.0) * (1 - dust),
            "glow": w.get("glow", 0.0)}


def beams_of(spots, pos, rot, level, lumens, reach=None):
    """The lights of drones that are on, for _light: places, ways, strengths and edges, 4 numbers
    each. spots: where they are on a drone (2, 3); pos (n, 3), rot (n, 3, 3), level (n, 2);
    lumens: what a watt in the room stands for; reach (n, 2): how far each shines, metres."""
    who, lamp = np.nonzero(np.asarray(level) > 0.001)
    if not len(who):
        return None
    pos, rot, level = np.asarray(pos)[who], np.asarray(rot)[who], np.asarray(level)[who, lamp]
    at = pos + np.einsum("kij,kj->ki", rot, spots[lamp])
    way = np.where(lamp[:, None] == 0, rot[:, :, 0], -rot[:, :, 2])         # ahead, and down
    far = np.full(len(who), FAR) if reach is None else reach[who, lamp]
    strength = (level * hw.LAMP_CANDELA[lamp] / lumens)[:, None] * BEAM
    return [np.column_stack(part).astype(np.float32) for part in (
        (at, far), (way, hw.LAMP_FOCUS[lamp]), (strength, hw.LAMP_NEAREST[lamp]),
        (hw.LAMP_EDGE[lamp], np.zeros((len(who), 2))))]


def measure(scene):
    """How many lux fall on things in it: from outside, and of its lamps."""
    scene.lux_day, scene.lux_lamp = (2.0 * float(one @ np.array((0.21, 0.72, 0.07))) * scene.lumens for one in (scene.glow, scene.lamp_glow))


class RoomView:
    """Make, use and close it on one thread."""

    def __init__(self, model):
        self.model, self.parts = model, plan.parts()
        sites = [model.site(f"light_{name}").id for name in hw.LAMPS]       # its lights, on the drone
        self.light_spots = model.body_pos[model.site_bodyid[sites]] + model.site_pos[sites]
        self.context = GLContext(16, 16)
        self.context.make_current()
        self.paint, self.shade, self.develop = _program(VERTEX, FRAGMENT), _program(VERTEX, BLANK), _program(OVER, DEVELOP)
        self.sensor, self.sensed = _program(OVER, SENSE), 0         # a drone's camera, and how many pictures it took
        self.dotted, self.dots = _program(DOT, DOTTED), None        # see scatter
        self.places = {}                            # where the settings of the programs are
        self.blank = gl.glGenVertexArrays(1)
        self.films = {}
        self.skin, self.slot = self.parts.skin, self.parts.slot
        self._load_pictures()
        self._load_skies()
        self.shadow, self.shadow_film = _make_shadow(SHADOW, gl.GL_DEPTH_COMPONENT32F)
        self._load_shapes()
        self.room, self.drone = _Batch(self.library), _Batch()
        self._load_drone()
        self.marks, self.crowd = _Batch(), None
        self.shown = self.scene = None
        self.average = self.gain = None             # exposure to whoever watches, and of a drone's camera
        gl.glEnable(gl.GL_DEPTH_TEST)
        gl.glEnable(gl.GL_MULTISAMPLE)
        gl.glPixelStorei(gl.GL_PACK_ALIGNMENT, 1)

    def close(self):
        self.context.free()

    head = None                                     # what the drones to watch wear: nothing
    target_half = 0.0125                            # m across half a target
    beams = None                                    # the lights of drones; see _paint
    small = 1.0                                     # how bright small things that glow are, targets too; see _faint
    now = None                                      # how much light the room has, see room_light.py; None: as usual
    still = False                                   # paused: the blades stop too

    def wear(self, name):
        """A droid's head on every drone in draw(), "" for none."""
        if name == (self.head.name if self.head else ""):
            return
        self.context.make_current()
        if self.head:
            gl.glDeleteTextures(3, self.head.pictures)
            for batch in self.head.batches.values():
                gl.glDeleteBuffers(3, [batch.corners, batch.rows, batch.orders])
                gl.glDeleteVertexArrays(1, [batch.vao])
        self.head = SimpleNamespace(name=name, batches={}, many=None, pictures=self._head_pictures(name)) if name else None

    def scatter(self, points, place):
        """Points (n, 3) to show in the room in draw(), None for none, coloured by how far they are from ``place``."""
        if points is None or not len(points):
            self.dots = None
            return
        self.context.make_current()
        if not hasattr(self, "dots_kept"):
            self.dots_kept = gl.glGenVertexArrays(1), gl.glGenBuffers(1)
            gl.glBindVertexArray(self.dots_kept[0])
            gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.dots_kept[1])
            for k in range(2):
                gl.glEnableVertexAttribArray(k)
                gl.glVertexAttribPointer(k, 3, gl.GL_FLOAT, False, 24, ctypes.c_void_p(12 * k))
        colour = rainbow(np.linalg.norm(points - place, axis=1) / MAP_BLUE)[:, ::-1] / 255.0
        rows = np.hstack((points, colour ** 2.2)).astype(np.float32)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.dots_kept[1])
        gl.glBufferData(gl.GL_ARRAY_BUFFER, rows.nbytes, rows, gl.GL_STREAM_DRAW)
        self.dots = len(rows)

    def _draw_dots(self, eye, camera, high):
        p = self.dotted
        gl.glUseProgram(p)
        gl.glEnable(gl.GL_PROGRAM_POINT_SIZE)
        gl.glEnable(0x8861)                         # point sprites: without it each has no inside in this kind of context
        self._set(p, "camera", gl.glUniformMatrix4fv, 1, True, camera.astype(np.float32))
        self._set(p, "eye", gl.glUniform3f, *eye)
        self._set(p, "large", gl.glUniform1f, 0.012 * high)
        self._set(p, "bright", gl.glUniform1f, max(self.average or 1.0, 1e-8) / (GREY * self.evening * max(self._sight(), 0.05)))
        gl.glBindVertexArray(self.dots_kept[0])
        gl.glDrawArrays(gl.GL_POINTS, 0, self.dots)

    colours = {}

    def dye(self, colours):
        """Colours for the parts of every drone in draw(), see dress.py."""
        if colours != self.colours:
            self.colours, self.crowd = colours, None        # they are made ready again

    def _head_pictures(self, name):
        if not hasattr(self, "worn"):
            self.worn = _program(VERTEX, WORN)
        made = gl.glGenTextures(3)
        for n, (texture, file) in enumerate(zip(made, heads.read(name)[2])):
            picture = np.asarray(Image.open(io.BytesIO(file)).convert("RGB"))
            high, wide, _ = picture.shape
            gl.glBindTexture(gl.GL_TEXTURE_2D, texture)
            gl.glTexStorage2D(gl.GL_TEXTURE_2D, 1 + int(math.log2(wide)), gl.GL_RGBA8 if n == 2 else gl.GL_SRGB8_ALPHA8, wide, high)
            gl.glPixelStorei(gl.GL_UNPACK_ALIGNMENT, 1)
            gl.glTexSubImage2D(gl.GL_TEXTURE_2D, 0, 0, 0, wide, high, gl.GL_RGB, gl.GL_UNSIGNED_BYTE, np.ascontiguousarray(picture))
            gl.glGenerateMipmap(gl.GL_TEXTURE_2D)
            gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, gl.GL_LINEAR_MIPMAP_LINEAR)
            gl.glTexParameterf(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MAX_ANISOTROPY, 8.0)
        return made

    def _place_heads(self, pos, rot):
        """One on every drone, a simpler one when there are many."""
        head, many = self.head, len(pos)
        simple = many > 1
        if simple not in head.batches:
            head.batches[simple] = _Batch()
            solid, glass, _ = heads.read(head.name, simple)
            head.batches[simple].shape = np.concatenate((solid, glass)), len(solid), len(glass)
        batch = head.batch = head.batches[simple]
        if getattr(batch, "many", None) != many:
            corners, solid, glass = batch.shape
            batch.many = many
            batch.placed = np.array([_row(np.zeros(12), (1, 1, 1), picture=-2)] * many + [_row(np.zeros(12), (0.05, 0.06, 0.07), 0.22, 0.15)] * many, np.float32)
            batch.fill(batch.placed, [(0, solid)] * many + [(solid, glass)] * many, corners)
        batch.placed[:, :12] = np.tile(np.concatenate((rot, pos[:, :, None]), axis=2).reshape(-1, 12), (2, 1))
        batch.move(batch.placed)

    def _light_heads(self, *how):
        """Gets ready to draw them, as _light does for all else."""
        usual, self.paint = self.paint, self.worn
        self._light(*how)
        for n, (name, picture) in enumerate(zip(("glowing", "colours", "surface"), self.head.pictures)):
            self._set(self.worn, name, gl.glUniform1i, 2 + n)
            gl.glActiveTexture(gl.GL_TEXTURE2 + n)
            gl.glBindTexture(gl.GL_TEXTURE_2D, picture)
        gl.glActiveTexture(gl.GL_TEXTURE0)
        self._set(self.worn, "shining", gl.glUniform1f, 18 * (self.average or 0.0) / self._sight())    # as bright in any room
        self.paint = usual

    def _set(self, program, name, how, *value):
        if (program, name) not in self.places:
            self.places[program, name] = gl.glGetUniformLocation(program, name)
        how(self.places[program, name], *value)

    # ---- things that stay --------------------------------------------------- #
    def _load_pictures(self):
        pictures = self.parts.small
        many, high, wide, _ = pictures.shape
        self.pictures = gl.glGenTextures(1)
        gl.glBindTexture(gl.GL_TEXTURE_2D_ARRAY, self.pictures)
        gl.glTexStorage3D(gl.GL_TEXTURE_2D_ARRAY, 1 + int(math.log2(wide)), gl.GL_SRGB8_ALPHA8, wide, high, many)
        gl.glPixelStorei(gl.GL_UNPACK_ALIGNMENT, 1)
        for n in range(many):
            gl.glTexSubImage3D(gl.GL_TEXTURE_2D_ARRAY, 0, 0, 0, n, wide, high, 1, gl.GL_RGB, gl.GL_UNSIGNED_BYTE, np.ascontiguousarray(pictures[n]))
        gl.glGenerateMipmap(gl.GL_TEXTURE_2D_ARRAY)
        gl.glTexParameteri(gl.GL_TEXTURE_2D_ARRAY, gl.GL_TEXTURE_MIN_FILTER, gl.GL_LINEAR_MIPMAP_LINEAR)
        gl.glTexParameterf(gl.GL_TEXTURE_2D_ARRAY, gl.GL_TEXTURE_MAX_ANISOTROPY, 8.0)

    def _load_skies(self):
        """The round photos of what is far away."""
        self.beyond, wide = _program(OVER, FAR_AWAY), self.SKY
        self.skies = gl.glGenTextures(1)
        gl.glBindTexture(gl.GL_TEXTURE_2D_ARRAY, self.skies)
        gl.glTexStorage3D(gl.GL_TEXTURE_2D_ARRAY, 1 + int(math.log2(wide)), gl.GL_SRGB8_ALPHA8, wide, wide // 2, len(views.NAMES))
        gl.glPixelStorei(gl.GL_UNPACK_ALIGNMENT, 1)
        for n, name in enumerate(views.NAMES):
            picture = Image.open(plan.HERE / "textures" / f"sky_{name}.jpg").convert("RGB").resize((wide, wide // 2), Image.Resampling.BOX)
            gl.glTexSubImage3D(gl.GL_TEXTURE_2D_ARRAY, 0, 0, 0, n, wide, wide // 2, 1, gl.GL_RGB, gl.GL_UNSIGNED_BYTE, np.ascontiguousarray(picture))
        gl.glGenerateMipmap(gl.GL_TEXTURE_2D_ARRAY)
        gl.glTexParameteri(gl.GL_TEXTURE_2D_ARRAY, gl.GL_TEXTURE_MIN_FILTER, gl.GL_LINEAR_MIPMAP_LINEAR)
        gl.glTexParameteri(gl.GL_TEXTURE_2D_ARRAY, gl.GL_TEXTURE_WRAP_T, gl.GL_CLAMP_TO_EDGE)

    def _draw_far(self, scene, eye, camera, most, day):
        """What is far away, behind everything else: call it first."""
        far = getattr(scene, "around", None)
        if far is None:
            return
        p, one = self.beyond, gl.glUniform1f
        gl.glUseProgram(p)
        self._set(p, "back", gl.glUniformMatrix4fv, 1, True, np.linalg.inv(camera).astype(np.float32))
        self._set(p, "eye", gl.glUniform3f, *eye)
        self._set(p, "middle", gl.glUniform3f, *far.middle, views.GROUND + views.TALL)
        self._set(p, "bright", gl.glUniform3f, *(day * self.outer * scene.sky))
        for name, value in (("layer", far.variant), ("heading", far.heading), ("dome", far.far), ("ground", views.GROUND), ("most", most)):
            self._set(p, name, one, value)
        self._set(p, "skies", gl.glUniform1i, 0)
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D_ARRAY, self.skies)
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glBindVertexArray(self.blank)
        gl.glDrawArrays(gl.GL_TRIANGLES, 0, 3)
        gl.glEnable(gl.GL_DEPTH_TEST)

    def shape(self, number):
        """The corners of a ready made shape: place, normal, and where on its picture."""
        part = self.parts.parts[number]
        span = slice(part["first"], part["first"] + part["count"])
        order = np.argsort(self.slot[span], kind="stable")          # material by material
        return np.concatenate((self.parts.tri[span].reshape(-1, 3, 3), self.skin[span]), axis=2)[order].reshape(-1, 8)

    def _load_shapes(self):
        """All ready made shapes, once. starts: shape -> [(slot, first corner, how many)]"""
        parts = self.parts.parts
        self.library = gl.glGenBuffers(1)
        gl.glBindBuffer(gl.GL_ARRAY_BUFFER, self.library)
        gl.glBufferData(gl.GL_ARRAY_BUFFER, 32 * 3 * sum(p["count"] for p in parts), None, gl.GL_STATIC_DRAW)
        self.starts, self.reach, many = [], {}, 0       # reach: first corner -> the middle and half the size of what starts there
        for number, part in enumerate(parts):
            corners = np.ascontiguousarray(self.shape(number), np.float32)
            gl.glBufferSubData(gl.GL_ARRAY_BUFFER, 32 * many, corners.nbytes, corners)
            slots = np.sort(self.slot[part["first"]:part["first"] + part["count"]])
            edges = np.flatnonzero(np.diff(slots, prepend=-1, append=-1).astype(int))
            self.starts.append([(int(slots[a]), many + 3 * int(a), 3 * int(b - a)) for a, b in zip(edges, edges[1:])])
            for a, b in zip(edges, edges[1:]):
                low, high = corners.reshape(-1, 8)[3 * a:3 * b, :3].min(0), corners.reshape(-1, 8)[3 * a:3 * b, :3].max(0)
                self.reach[many + 3 * int(a)] = *((low + high) / 2), *((high - low) / 2)
            many += len(corners)

    def _load_drone(self):
        """What the drone is made of, from the MuJoCo model, in the drone's own frame."""
        m, corners, rows, ranges, places = self.model, [], [], [], []
        body = m.body("drone").id
        data = mujoco.MjData(m)
        start = m.jnt_qposadr[m.body_jntadr[body]]
        data.qpos[start:start + 7] = (0, 0, 0, 1, 0, 0, 0)
        mujoco.mj_kinematics(m, data)
        self.propellers = []                    # which parts are, m1 to m4
        self.leds = []                          # which part each light is, ahead and down
        self.kinds = []                         # of every part: what it belongs to, of hw.PARTS
        self.motors = np.array([m.site(f"m{k}").pos for k in range(1, 5)]) * (1, 1, 0)
        ready = {}
        for n, part in enumerate(self.parts.parts[:2]):         # the 1 m box and rod
            span = slice(part["first"], part["first"] + part["count"])
            ready[n] = np.concatenate((self.parts.tri[span].reshape(-1, 3), self.skin[span].reshape(-1, 5)), axis=1)
        around, up = np.meshgrid(np.linspace(0, 2 * math.pi, 25), np.linspace(-math.pi / 2, math.pi / 2, 13))
        ball = np.stack((np.cos(up) * np.cos(around), np.cos(up) * np.sin(around), np.sin(up)), axis=-1)
        quads = np.stack((ball[:-1, :-1], ball[:-1, 1:], ball[1:, 1:], ball[:-1, :-1], ball[1:, 1:], ball[1:, :-1]), axis=2).reshape(-1, 3)
        ready["ball"] = np.concatenate((quads / 2, quads, quads[:, :2]), axis=1)
        many = 0
        for g in range(m.ngeom):
            kind = m.geom_type[g]
            if m.geom_group[g] > 2 or m.body_rootid[m.geom_bodyid[g]] != body:
                continue
            stretch = 2 * m.geom_size[g]
            if kind == mujoco.mjtGeom.mjGEOM_MESH:
                mesh = m.geom_dataid[g]
                face = slice(m.mesh_faceadr[mesh], m.mesh_faceadr[mesh] + m.mesh_facenum[mesh])
                spots = m.mesh_vert[m.mesh_vertadr[mesh] + m.mesh_face[face]].reshape(-1, 3)
                normals = m.mesh_normal[m.mesh_normaladr[mesh] + m.mesh_facenormal[face]].reshape(-1, 3)
                shape, stretch = np.concatenate((spots, normals, np.zeros((len(spots), 2))), axis=1), np.ones(3)
            elif kind == mujoco.mjtGeom.mjGEOM_BOX:
                shape = ready[0]
            elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
                shape, stretch = ready[1], 2 * m.geom_size[g][[0, 0, 1]]
            else:
                shape, stretch = ready["ball"], 2 * m.geom_size[g][[0, 0, 0]]
            material = m.geom_matid[g]
            colour = m.mat_rgba[material] if material >= 0 else m.geom_rgba[g]
            bright = float(m.mat_emission[material]) if material >= 0 else 0.0
            place = np.column_stack((data.geom_xmat[g].reshape(3, 3) * stretch, data.geom_xpos[g]))
            pieces, name = [shape], m.mat(int(material)).name if material >= 0 else ""
            kinds = [hw.part_of(name, data.geom_xpos[g])]
            if name == hw.FRAME:          # one shape too: its arms apart from its middle
                middle = np.abs(shape[:, :3].reshape(-1, 3, 3).mean(1) @ place[:, :3].T + place[:, 3])[:, :2].min(1)
                pieces = [shape.reshape(-1, 3, shape.shape[1])[side].reshape(-1, shape.shape[1]) for side in (middle <= hw.ARM, middle > hw.ARM)]
                kinds = ["base", "arms"]
            elif name == hw.BLADES:      # all four are one shape: apart, to turn
                middle = (shape[:, :3].reshape(-1, 3, 3).mean(1) @ place[:, :3].T + place[:, 3])[:, :2]
                motor = np.linalg.norm(middle[:, None] - self.motors[None, :, :2], axis=2).argmin(1)
                pieces = [shape.reshape(-1, 3, shape.shape[1])[motor == k].reshape(-1, shape.shape[1]) for k in range(4)]
                self.propellers = list(range(len(rows), len(rows) + 4))
                kinds = kinds * 4
            if name == "led":
                self.leds.append(len(rows))
            self.kinds += kinds
            for piece in pieces:
                places.append(place)
                rows.append(_row(np.zeros(12), colour[:3] ** 2.2, min(float(colour[3]), 1.0), 0.4, glow=bright))
                ranges.append((many, len(piece)))
                corners.append(piece)
                many += len(piece)
        self.ball, self.rod = ready["ball"], ready[1]           # 1 m across; 1 m long
        self.parts_of_drone = places, rows, ranges, corners

    def drone_parts(self, propellers=True, blur=((0.5, 0.5, 0.5), 0.25)):
        """(places in its own frame, rows, ranges, corners) to draw one drone. The last four
        are the discs its propellers blur to, of this colour and solidity."""
        places, rows, ranges, corners = (list(part) for part in self.parts_of_drone)
        if not propellers:
            places, rows, ranges = ([one for k, one in enumerate(part) if k not in self.propellers]
                                    for part in (places, rows, ranges))
        first = sum(len(c) for c in corners)
        for k in range(1, 5):
            at, wide = self.model.site(f"m{k}").pos + (0, 0, hw.ROTOR_HEIGHT), 2 * hw.PROP_RADIUS
            places.append(np.column_stack((np.diag((wide, wide, 0.001)), at)))
            rows.append(_row(np.zeros(12), *blur, 0.4))
            ranges.append((first, len(self.rod)))
        return np.array(places), np.array(rows, np.float32), ranges, np.concatenate((*corners, self.rod))

    # ---- drones to watch ------------------------------------------------------ #
    def _gather(self, pos, rot, spinning, lamps, colours, targets, lines, later):
        """Puts every drone in its place, and the targets, with a line from each drone or not.
        later: the spots after those, in white."""
        later = later if targets is not None else None
        many = len(pos), colours is not None, targets is not None, lines, later is not None
        if self.crowd is None or self.crowd.many != many:
            places, rows, ranges, corners = self.drone_parts()
            places, rows, ranges = places[:-4], rows[:-4], ranges[:-4]      # its blades turn, so no blur
            crowd = self.crowd = SimpleNamespace(many=many, places=places, rows=np.tile(rows, (len(pos), 1)), marks=None)
            crowd.angle, crowd.moment = np.zeros((len(pos), 4)), time.perf_counter()
            shaped = crowd.rows.reshape(len(pos), len(rows), ROW)
            for k, part in enumerate(self.kinds):
                if part in self.colours:
                    shaped[:, k, 12:15] = dress.light(self.colours[part])
            if colours is not None:             # they tell the drones apart
                shaped[:, self.propellers, 12:15] = colours[:, None]
            self.drone.fill(crowd.rows, ranges * len(pos), corners)
            if targets is not None:
                shades = np.tile((1.0, 0.45, 0.1), (len(pos), 1)) if colours is None else colours
                crowd.marks = np.array([_row(np.zeros(12), c, 0.85, 0.5, glow=1.0) for c in shades]
                                       + [_row(np.zeros(12), c, 0.35, 0.5, glow=1.0) for c in shades if lines]
                                       + [_row(np.zeros(12), (0.9, 0.9, 0.9), 0.85, 0.5, glow=1.0)] * (0 if later is None else len(later)), np.float32)
                self.marks.fill(crowd.marks, [(0, len(self.ball))] * len(pos) + [(len(self.ball), len(self.rod))] * (len(pos) if lines else 0)
                                + [(0, len(self.ball))] * (0 if later is None else len(later)),
                                np.concatenate((self.ball, self.rod)))
        crowd = self.crowd
        placed = np.einsum("nij,pjk->npik", rot, crowd.places)
        if self.propellers:
            now = time.perf_counter()
            crowd.angle += (not self.still) * SWEEPING * (now - crowd.moment) * hw.TURNS * np.asarray(spinning, bool)
            crowd.moment = now
            blades = crowd.places[self.propellers]
            blades[..., 3] -= self.motors
            c, s = np.cos(crowd.angle), np.sin(crowd.angle)
            turn = np.zeros((*c.shape, 3, 3))
            turn[..., 0, 0], turn[..., 0, 1], turn[..., 1, 0], turn[..., 1, 1], turn[..., 2, 2] = c, -s, s, c, 1
            turned = turn @ blades
            turned[..., 3] += self.motors
            placed[:, self.propellers] = rot[:, None] @ turned
        placed[..., 3] += pos[:, None]
        crowd.rows[:, :12] = placed.reshape(-1, 12)
        crowd.rows.reshape(len(pos), -1, ROW)[:, self.leds, 18] = 1000.0 * np.asarray(lamps)    # as bright as can be shown
        self.drone.move(crowd.rows)
        if targets is not None:
            way = targets - pos
            far = np.linalg.norm(way, axis=1, keepdims=True)
            way = way / np.maximum(far, 1e-6)
            side = np.cross(way, np.where(np.abs(way[:, 2:]) < 0.9, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)))
            side /= np.linalg.norm(side, axis=1, keepdims=True)
            ball = np.zeros((len(pos), 3, 4))
            ball[:, range(3), range(3)], ball[:, :, 3] = 2 * self.target_half, targets
            line = np.stack((0.004 * side, 0.004 * np.cross(way, side), way * far, (pos + targets) / 2), axis=2)
            placed = [ball, line] if lines else [ball]
            if later is not None:               # nothing to see where none comes after
                after = np.zeros((len(pos), 3, 4))
                shown = np.linalg.norm(later - targets, axis=1) > 0.01
                after[:, range(3), range(3)], after[:, :, 3] = 2 * SMALL_BALL * self.target_half * shown[:, None], later
                placed.append(after)
            crowd.marks[:, :12] = np.concatenate(placed).reshape(-1, 12)
            self.marks.move(crowd.marks)

    def _shine(self, room, eye, pos, rot, spinning, lamps, lumens):
        """The lights of the drones nearest to eye, each ending behind the first thing it meets."""
        pos, rot, lamps = (np.asarray(part) for part in (pos, rot, lamps))
        near = np.flatnonzero(lamps.max(axis=1) > 0.001)
        if not len(near):
            return None
        near = near[np.argsort(((pos[near] - eye) ** 2).sum(axis=1))[:BEAMS // 2]]
        pos, rot, reach = pos[near], rot[near], np.empty((len(near), 2))
        ways = AROUND / np.linalg.norm(AROUND, axis=1, keepdims=True)
        for k in range(len(near)):
            for n, axes in enumerate((rot[k], rot[k][:, [2, 1, 0]] * (-1, 1, 1))):          # ahead, and down
                reach[k, n] = room.rays(pos[k] + rot[k] @ self.light_spots[n], ways @ axes.T, FAR).max()
        return beams_of(self.light_spots, pos, rot, lamps[near], lumens, reach)

    # ---- a new room ---------------------------------------------------------- #
    def _describe(self, room):
        """(its light, a row for everything in it, and which corners each row draws)"""
        where, shape = room.places()
        parts, pictures = self.parts, self.parts.pictures
        want = conditions.CONDITIONS[room.condition]
        bulbs, lit = conditions.lamps_of(room.condition)       # drawn as if they were on, see scene.lit
        lamps, rows, ranges = [], [], []

        for item in room.items:
            if item.sketch:
                recipes = sketch.dress(item.name, item.variant, [r["recipe"] for r in item.sketch.materials], item.look, prints=parts.prints)
                made = [_material(r, pictures) for r in recipes]
                for n, (row, slot, grain) in enumerate(zip(item.sketch.rows, item.sketch.slots, item.sketch.grain)):
                    _, first, count = self.starts[row[9]][0]
                    rows.append(_row(where[item.piece + n], **made[slot], size=row[6:9], grain=grain))
                    ranges.append((first, count))
                continue
            part = parts.parts[shape[item.piece]]
            lamp = None
            if item.name in conditions.LAMPS:
                colour, power = bulbs.get(item.name, (None, 1))
                lamp = item.name in bulbs, colour, power
            made = [_material(r, pictures) for r in sketch.dress(item.name, item.variant, part["materials"], item.look, lamp, parts.prints)]
            for slot, first, count in self.starts[shape[item.piece]]:
                shines = lamp and lamp[0] and made[slot].get("glow")
                rows.append(_row(where[item.piece], **{**made[slot], "glow": -made[slot]["glow"]} if shines else made[slot]))
                ranges.append((first, count))
                if shines:
                    lamp_ = self._lamp(part, slot, where[item.piece], made[slot])
                    if item.name in conditions.OUTSIDE_LAMPS:
                        way = -where[item.piece][:, 1] if item.name == "Outside lamp" else np.zeros(3)
                        lamp_ = lamp_[0] + 0.05 * way, (*way, -1), lamp_[2], float((lamp_[0] - where[item.piece][:, 3]) @ way) + 0.05
                    lamps.append(lamp_)

        power, tint = want["window"]
        for middle, way, (w, h) in room.windows:
            lamps.append((np.array(middle), (*(*way, 0)[:3], 1), power * w * h * np.array(tint)))
        # night: by the moon there is far less light than whoever watches is shown.
        scene = SimpleNamespace(sun=None, lumens=hw.LUMENS, lit=lit, night=hw.LUMENS_AT_NIGHT.get(room.condition, hw.LUMENS) / hw.LUMENS)
        light, own = (sum((l[2] for l in lamps if l[1][3] == window), np.zeros(3)) for window in (1, 0))
        if want["sun"]:
            way, strength, colour, _ = want["sun"]
            a = math.radians(room.facing)
            way = np.array((way[0] * math.cos(a) - way[1] * math.sin(a), way[0] * math.sin(a) + way[1] * math.cos(a), way[2]))
            way /= np.linalg.norm(way)
            scene.sun = way, strength * np.array(colour), self._sun_view(room, way)
            for _, facing, (w, h) in room.windows:
                light = light + strength * np.array(colour) * w * h * max(way @ (*facing, 0)[:3], 0)
        walls = 2 * (room.wide * room.deep + (room.wide + room.deep) * room.high)
        scene.glow, scene.lamp_glow = (SHINE / (1 - SHINE) * one / walls for one in (light, own))
        scene.screens, scene.areas = room.screens[:SCREENS], self._areas(room, lamps, light, own, walls)
        measure(scene)
        rank = sorted(lamps, key=lambda one: (-one[1][3], -one[2].sum()))     # the windows first
        scene.lamps = [l for l in rank if l[1][3] >= 0][:LIGHTS] + [l for l in rank if l[1][3] < 0][:YARD_LIGHTS]
        scene.sky = want["view"][0] * np.array(want["view"][1])
        scene.outdoors, scene.around = math.pi * np.array(conditions.sky_of(room.condition)), room.around
        scene.condition = room.condition
        scene.outer, scene.size = float(conditions.OUTER[room.condition]), (room.wide / 2 + 0.12, room.deep / 2 + 0.12, room.high)
        return scene, rows, ranges

    @staticmethod
    def _areas(room, lamps, light, own, walls):
        """Of every room: its box, how high it is, and how bright it is all over, from outside and of lamps, beside
        the whole place. Then of the garage and the shed: how bright beside the open sky. (rows, how many are rooms)"""
        found = []
        for a in room.areas:
            x0, y0, x1, y1 = a.box
            part = 2 * ((x1 - x0) * (y1 - y0) + (x1 - x0 + y1 - y0) * room.high) / walls
            here = [l for l in lamps if x0 - 0.2 < l[0][0] < x1 + 0.2 and y0 - 0.2 < l[0][1] < y1 + 0.2]
            much = []
            for window, all_ in ((1, sum(l[2].sum() for l in lamps if l[1][3] == 1)), (0, own.sum())):
                mine = sum(l[2].sum() for l in here if l[1][3] == window)
                much.append(min(0.25 + 0.75 * mine / all_ / part, 2.5) if all_ else 1.0)     # some comes in from next door
            found += [((x0 - 0.12, y0 - 0.12, x1 + 0.12, y1 + 0.12), (room.high + 0.02,) * 2, (*much, 0.0)) for x0, y0, x1, y1 in layouts.rooms_of(a)]
        found = found[:AREAS - len(room.sheds)]
        return found + [(s.box, (s.high, s.top), (0.0, 0.0, 0.04 + 1.6 * s.open)) for s in room.sheds], len(found)

    def _lamp(self, part, slot, where, made):
        """A glowing part of an item, as a single point of light."""
        span = slice(part["first"], part["first"] + part["count"])
        tri = self.parts.tri[span][self.slot[span] == slot].reshape(-1, 3, 3) @ where[:, :3].T + where[:, 3]
        area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1) / 2
        return area @ tri.mean(1) / area.sum(), (0, 0, 0, 0), math.pi * made["glow"] * area.sum() * np.array(made["colour"])

    SKY = 2048                                  # pixels round the photos of what is far away

    def _sun_view(self, room, way):
        x0, y0, x1, y1 = room.plot                 # its shadow picture holds the whole plot
        middle, reach = np.array(((x0 + x1) / 2, (y0 + y1) / 2, room.top / 2)), math.hypot(x1 - x0, y1 - y0, room.top) / 2 + 0.5
        side = np.cross(way, (0, 0, 1))
        side /= np.linalg.norm(side)
        up = np.cross(side, way)
        view = np.eye(4)
        for n, axis in enumerate((side, up, way)):
            view[n, :3], view[n, 3] = axis / reach, -axis @ middle / reach
        return view

    # ---- a picture ------------------------------------------------------------ #
    def _film(self, width, height):
        if (width, height) not in self.films:
            if len(self.films) > 2:             # the picture was made larger or smaller
                for sharp, soft, last, film, _, kept in self.films.values():
                    gl.glDeleteFramebuffers(3, [sharp, soft, last])
                    gl.glDeleteRenderbuffers(3, kept)
                    gl.glDeleteTextures(1, [film])
                self.films.clear()
            sharp, soft, last = gl.glGenFramebuffers(3)
            colour, depth, out = gl.glGenRenderbuffers(3)
            for buffer, kind, samples in ((colour, gl.GL_RGBA16F, SAMPLES), (depth, gl.GL_DEPTH_COMPONENT32F, SAMPLES), (out, gl.GL_RGBA8, 0)):
                gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, buffer)
                gl.glRenderbufferStorageMultisample(gl.GL_RENDERBUFFER, samples, kind, width, height)
            film, levels = gl.glGenTextures(1), 1 + int(math.log2(max(width, height)))
            gl.glBindTexture(gl.GL_TEXTURE_2D, film)
            gl.glTexStorage2D(gl.GL_TEXTURE_2D, levels, gl.GL_RGBA16F, width, height)
            gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, gl.GL_NEAREST)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, sharp)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_RENDERBUFFER, colour)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_RENDERBUFFER, depth)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, soft)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, film, 0)
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, last)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_RENDERBUFFER, out)
            self.films[width, height] = sharp, soft, last, film, levels, [colour, depth, out]
        return self.films[width, height]

    def draw(self, room, drones, eye, axes, fovy, width, height, colours=None, targets=None, lines=True, later=None):
        """An (height, width, 4) picture: blue, green, red, nothing. axes: the camera's right, up and back as columns.
        drones: where they are (n, 3), body to world (n, 3, 3), which propellers turn
        (n, 4) and how bright their two lights are (n, 2). colours (n, 3) tell them apart; targets (n, 3) are shown when given,
        with lines to them, and the spots after those, later (n, 3)."""
        self._set_up(room, drones, eye, colours, targets, lines, later, hw.LUMENS)
        self.levels = sensed(self.scene, self.now or (1.0, float(self.scene.lit), 0.0))
        self.small = self._faint(np.sum(drones[3]))
        self._adapt(eye)
        for _ in range(3 if self.average is None else 1):       # a new room: find the exposure first
            picture = self._expose(eye, self._camera(eye, axes, math.tan(math.radians(fovy) / 2), width / height), width, height)
        return picture

    def sense(self, room, drones, eye, axes, spin, seconds, colours=None, targets=None, lines=True, later=None):
        """A (SENSED, as much wider as it is, 4) picture as a drone's own camera takes it. As draw(), whose targets it is given
        only so that both can take turns without making the drones anew: it does not show them. spin: how
        fast the camera turns about its right, up and back, rad/s; seconds since its last picture."""
        self._set_up(room, drones, eye, colours, targets, lines, later, None)
        shape = hw.EYE_SHAPE
        across = round(SENSED * shape)
        side, lumens, shown_ = 2 * SENSED, self.scene.lumens, self.outer
        self.outer = getattr(self.scene, "outer", 1.0)        # it sees what there is
        self.levels = sensed(self.scene, self.now or (1.0, float(self.scene.lit), 0.0))
        self.small, first = 1.0, self.gain is None
        _, _, last, film, *_ = self._paint(eye, self._camera(eye, axes, hw.EYE_HALF * WIDE, shape),
                                           1000.0 if first else 4.0 / self.gain, 2 * across, side, bare=True)
        self.outer = shown_
        gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, gl.GL_LINEAR)
        small = np.empty((1, hw.EYE_SIDE, hw.EYE_WIDE, 4), np.float32)          # that much smaller a copy
        gl.glGetTexImage(gl.GL_TEXTURE_2D, int(math.log2(side // hw.EYE_SIDE)), gl.GL_RGBA, gl.GL_FLOAT, small)
        light = small[..., :3]
        gain = np.array([1.0 / max(float((light @ hw.EYE_GREYS).mean()), 1e-6) if first else self.gain])
        for _ in range(12 if first else 1):                                     # it has been on for a while
            gain = hw.eye_gain(light, gain, np.array([lumens]), 0.7 if first else 1.0 - math.exp(-4.0 * seconds))
        self.gain, self.sensed = float(gain[0]), self.sensed + 1

        p = self.sensor
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, last)
        gl.glViewport(0, 0, across, SENSED)
        gl.glUseProgram(p)
        self._set(p, "film", gl.glUniform1i, 0)
        self._set(p, "spin", gl.glUniform3f, *spin)
        self._set(p, "lens", gl.glUniform4f, hw.EYE_HALF, hw.EYE_BEND, hw.EYE_READ, hw.eye_time(self.gain, lumens))
        shared = (hw.EYE_PIXELS / SENSED) ** 2     # pixels averaged into one of these
        self._set(p, "noise", gl.glUniform4f, shared * hw.EYE_FULL, shared * hw.EYE_BEFORE, shared * hw.EYE_AFTER, 1 / (shared * 12 * 255 ** 2))
        self._set(p, "soft", gl.glUniform3f, *hw.SOFT, hw.STRIPES)
        self._set(p, "wide", gl.glUniform1f, WIDE)
        self._set(p, "gain", gl.glUniform1f, self.gain)
        self._set(p, "more", gl.glUniform1f, max(self.gain / (hw.EYE_FILL * lumens), 1.0))
        self._set(p, "turn", gl.glUniform1i, self.sensed)
        self._set(p, "shape", gl.glUniform1f, shape)
        self._set(p, "colour", gl.glUniform1i, hw.EYE_COLOUR)
        return self._finish(across, SENSED)

    evening = 1.0                                   # how bright pictures look beside usual ones
    outer = 1.0                                     # how many times stronger the light outside is drawn than it was worked out

    def _adapt(self, eye):
        """How much brighter it looks outside than in the rooms, to whoever watches from there."""
        scene, seen = self.scene, np.array((0.21, 0.72, 0.07))
        real = getattr(scene, "outer", 1.0)
        if real == 1.0:
            self.outer = self.evening = 1.0
            return
        day, sun, lamp = self.levels
        inside = max(float((day * scene.glow + lamp * scene.lamp_glow) @ seen), 1e-9)
        outside = max(float(day * scene.outdoors @ seen + (sun * max(-scene.sun[0][2], 0.0) * scene.sun[1] @ seen if scene.sun else 0.0)), 1e-9)
        wide, deep, high = scene.size
        out = abs(eye[0]) > wide or abs(eye[1]) > deep or eye[2] > high
        look = conditions.LOOKS.get(scene.condition, conditions.NIGHT_LOOKS) / conditions.LOOKS["midday"] if out else 1.0      # evenings are not to look like noon
        self.evening = look if self.average is None else self.evening + 0.1 * (look - self.evening)
        want = min(real, max(1.0, (BEYOND if out else WITHIN) * inside / outside))
        self.outer = want if self.average is None else self.outer * (want / self.outer) ** 0.1

    def meet(self, room):
        """Gets this room ready to draw, unless it is. Returns its light."""
        self.context.make_current()
        if self.shown != (id(room), room.key):
            self.scene, rows, ranges = self._describe(room)
            self.room.fill(np.array(rows, np.float32), ranges)
            self.shown, self.average, self.gain = (id(room), room.key), None, None
        return self.scene

    def _set_up(self, room, drones, eye, colours, targets, lines, later, lumens):
        """Everything where it is now, and its light. lumens: what the drones' lights are measured by, None
        for the room's own."""
        self.meet(room)
        self._gather(*drones, colours, targets, lines, later)
        if self.head:
            self._place_heads(np.asarray(drones[0]), np.asarray(drones[1]))
        self.beams = self._shine(room, np.asarray(eye, float), *drones, self.scene.lumens if lumens is None else lumens)
        if self.scene.sun:
            self._draw_shadow(self.scene, (self.shadow, self.shadow_film), SHADOW, self.room, self.drone, *([self.head.batch] if self.head else []))

    @staticmethod
    def _camera(eye, axes, half, shape):
        """From the room to the picture. half: how far up it sees, a metre ahead; shape: how much wider it is."""
        eye, axes = np.asarray(eye, float), np.asarray(axes, float).reshape(3, 3)
        view = np.eye(4)
        view[:3, :3], view[:3, 3] = axes.T, -axes.T @ eye
        f = 1 / half
        return np.array(((f / shape, 0, 0, 0), (0, f, 0, 0), (0, 0, (FAR + NEAR) / (NEAR - FAR), 2 * FAR * NEAR / (NEAR - FAR)), (0, 0, -1, 0))) @ view

    def _draw_shadow(self, scene, shadow, side, *batches):
        gl.glUseProgram(self.shade)
        self._set(self.shade, "camera", gl.glUniformMatrix4fv, 1, True, scene.sun[2].astype(np.float32))
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, shadow[1])
        gl.glViewport(0, 0, side, side)
        gl.glClear(gl.GL_DEPTH_BUFFER_BIT)
        for batch in batches:
            batch.draw()

    def _draw_all(self, *batches):
        for batch in batches:
            batch.draw()
        gl.glEnable(gl.GL_BLEND)
        gl.glBlendFuncSeparate(gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA, gl.GL_ZERO, gl.GL_ONE)
        gl.glDepthMask(False)
        for batch in batches:
            batch.draw(True)
        gl.glDepthMask(True)
        gl.glDisable(gl.GL_BLEND)

    def _light(self, scene, eye, camera, most, shadow, beams, levels):
        """Gets ready to draw what ``camera`` sees in the light of ``scene``. levels: how much of it there is
        from outside, of the sun and of the lamps."""
        day, sun, lamp = levels
        far = day * self.outer                      # outside
        p, vec3, many = self.paint, gl.glUniform3f, len(scene.lamps)
        gl.glUseProgram(p)
        self._set(p, "camera", gl.glUniformMatrix4fv, 1, True, camera.astype(np.float32))
        self._set(p, "eye", vec3, *eye)
        self._set(p, "glow", vec3, *(day * scene.glow + lamp * scene.lamp_glow))
        self._set(p, "bulb", gl.glUniform1f, lamp)
        self._set(p, "small", gl.glUniform1f, self.small)
        self._set(p, "most", gl.glUniform1f, most)
        self._set(p, "lamps", gl.glUniform1i, many)
        if many:
            at = np.array([(*l[0], l[3] if len(l) > 3 else 1) for l in scene.lamps], np.float32)
            way = np.array([l[1] for l in scene.lamps], np.float32)
            # A window shines most straight ahead, a lamp the same all around.
            light = np.array([(*(l[2] * (day / math.pi if l[1][3] > 0 else lamp / (4 * math.pi))), 0) for l in scene.lamps], np.float32)
            for name, value in (("lampAt", at), ("lampWay", way), ("lampLight", light)):
                self._set(p, name, gl.glUniform4fv, many, value)
        screens, (areas, inside) = getattr(scene, "screens", ()), getattr(scene, "areas", ((), 0))
        self._set(p, "walls", gl.glUniform1i, len(screens))
        self._set(p, "areas", gl.glUniform1i, len(areas))
        if screens:
            rows = np.array(screens, np.float32)
            self._set(p, "wallAt", gl.glUniform4fv, len(rows), rows[:, :4].copy())
            self._set(p, "wallHole", gl.glUniform4fv, len(rows), np.column_stack((rows[:, 4:], np.zeros(len(rows), np.float32))).astype(np.float32))
        if areas:
            sky = getattr(scene, "outdoors", scene.sky)
            self._set(p, "inside", gl.glUniform1i, inside)
            self._set(p, "areaBox", gl.glUniform4fv, len(areas), np.array([box for box, _, _ in areas], np.float32))
            self._set(p, "areaTop", gl.glUniform2fv, len(areas), np.array([top for _, top, _ in areas], np.float32))
            self._set(p, "areaGlow", gl.glUniform3fv, len(areas), np.array([day * a * scene.glow + far * c * sky + lamp * b * scene.lamp_glow for _, _, (a, b, c) in areas], np.float32))
        self._set(p, "outdoors", vec3, *(far * getattr(scene, "outdoors", scene.sky)))
        self._set(p, "outer", gl.glUniform1f, self.outer)
        self._set(p, "beams", gl.glUniform1i, len(beams[0]) if beams else 0)
        if beams:
            for name, value in zip(("beamAt", "beamWay", "beamLight", "beamEdge"), beams):
                self._set(p, name, gl.glUniform4fv, len(value), value)
        way, light, view = scene.sun or (np.zeros(3), np.zeros(3), np.eye(4))
        self._set(p, "sunWay", vec3, *way)
        self._set(p, "sunLight", vec3, *(sun * light))
        self._set(p, "sunView", gl.glUniformMatrix4fv, 1, True, view.astype(np.float32))
        self._set(p, "pictures", gl.glUniform1i, 0)
        self._set(p, "shadow", gl.glUniform1i, 1)
        gl.glActiveTexture(gl.GL_TEXTURE1)
        gl.glBindTexture(gl.GL_TEXTURE_2D, shadow)
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D_ARRAY, self.pictures)

    def _paint(self, eye, camera, most, width, height, bare=False):
        """The light that reaches a camera, on a film, with smaller copies of it. Returns that film."""
        films = sharp, soft, _, film, *_ = self._film(width, height)
        light = self.scene, eye, camera, most, self.shadow, self.beams, self.levels
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, sharp)
        gl.glViewport(0, 0, width, height)
        gl.glClearColor(*(self.levels[0] * self.outer * self.scene.sky), 1)
        gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
        self._draw_far(self.scene, eye, camera, most, self.levels[0])
        if self.head:
            self._light_heads(*light)
            self.head.batch.draw()
        self._light(*light)
        self._draw_all(self.room, self.drone, *([] if bare or self.crowd.marks is None else [self.marks]))
        if self.dots and not bare:
            self._draw_dots(eye, camera, height)
        if self.head:                               # and their glass
            self._light_heads(*light)
            gl.glEnable(gl.GL_BLEND)
            gl.glBlendFuncSeparate(gl.GL_SRC_ALPHA, gl.GL_ONE_MINUS_SRC_ALPHA, gl.GL_ZERO, gl.GL_ONE)
            gl.glDepthMask(False)
            self.head.batch.draw(True)
            gl.glDepthMask(True)
            gl.glDisable(gl.GL_BLEND)

        gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, sharp)
        gl.glBindFramebuffer(gl.GL_DRAW_FRAMEBUFFER, soft)
        gl.glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, gl.GL_COLOR_BUFFER_BIT, gl.GL_NEAREST)
        gl.glBindTexture(gl.GL_TEXTURE_2D, film)
        gl.glGenerateMipmap(gl.GL_TEXTURE_2D)
        return films

    def _expose(self, eye, camera, width, height):
        _, _, last, _, levels, _ = self._paint(eye, camera, 1000.0 if self.average is None else 20 * self.average, width, height)
        one = np.zeros((1, 1, 4), np.float32)
        gl.glGetTexImage(gl.GL_TEXTURE_2D, levels - 1, gl.GL_RGBA, gl.GL_FLOAT, one)
        now = max(float(one.ravel()[:3] @ (0.21, 0.72, 0.07)), 1e-8)
        self.average = now if self.average is None else self.average + 0.2 * (now - self.average)

        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, last)
        gl.glUseProgram(self.develop)
        self._set(self.develop, "film", gl.glUniform1i, 0)
        self._set(self.develop, "exposure", gl.glUniform1f, GREY * self.evening * self._sight() / max(self.average, now / 2.8))      # a flash dazzles, but not wholly
        return self._finish(width, height)

    def _sight(self):
        """How bright a picture should look: eyes get used to the dark, but in a dark room there are only faint
        shapes. 0.12: about how bright things look per light on them."""
        return self._look(2.0 * (self.average or 1.0) / 0.12 * hw.LUMENS)

    @staticmethod
    def _look(lux):
        return min(lux / FULL_SIGHT, 1.0) ** DARKER

    def _faint(self, lights):
        """What glows a little must not dazzle in the dark. lights: how many of the drones' own are on, each
        giving back about 10 lux."""
        scene = self.scene
        lux = max(self.levels[0] * scene.lux_day + self.levels[2] * scene.lux_lamp + 10.0 * lights, 1e-3)
        return min(1.0, lux / max(scene.lux_day + scene.lit * scene.lux_lamp, 1.0) * min(1.0 / self._look(lux), 4.0))

    def _finish(self, width, height):
        """Runs the program in use over the whole picture, and reads that."""
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glBindVertexArray(self.blank)
        gl.glDrawArrays(gl.GL_TRIANGLES, 0, 3)
        gl.glEnable(gl.GL_DEPTH_TEST)
        picture = np.empty((height, width, 4), np.uint8)
        gl.glReadPixels(0, 0, width, height, gl.GL_BGRA, gl.GL_UNSIGNED_BYTE, picture)
        return picture[::-1]
