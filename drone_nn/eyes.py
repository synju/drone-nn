"""What each drone's camera sees: the pictures the network flies by.

All cameras that are due are drawn side by side on the graphics card in one go, each in its
drone's own room or open ground, then put through the lens and read back small. The shapes
of everything are on the card once, so a new room only brings a list of what stands where.
How the real camera behaves is in hardware.py.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import mujoco
import numpy as np
from OpenGL import GL as gl

from . import hardware as hw
from .mapped import MapPictures
from .room_view import (FAR, NEAR, OVER, SAMPLES, WIDE, RoomView, _Batch, _make_shadow, _material, _program, _send,
                        _row, beams_of, measure)

import conditions                                       # noqa: E402  (room_view finds it)

FILM = 200                          # pixels drawn per picture from top to bottom, before the lens
SHADOW = 2048                       # over the whole plot
ACROSS = 8                          # pictures side by side on the film
MANY = 48                           # pictures drawn at a time
BLADES = 0.06                       # how much a spinning propeller hides, per side of its disc
DAYLIGHT = ("morning", "midday", "overcast", "sunset")
GROUNDS = ("concrete_floor_worn_001", "hangar_concrete_floor", "dirty_concrete", "square_tiles_03",
           "rubber_tiles", "old_wood_floor", "granite_tile", "concrete_floor_painted")
SURFACES = ("factory_brick", "concrete_wall_008", "rusty_painted_metal", "plywood", "weathered_planks",
            "white_rough_plaster", "yellow_plaster", "blue_metal_plate", "red_brick_03", "rough_wood")

# The lens: softens and bends the picture, darkens its corners, and smears it while the drone turns: some
# cameras also read their rows one after another. Several pixels of the sensor each way make one of ours.
LENS = """#version 430
in vec2 uv;
uniform sampler2D film;
uniform vec2 corner, size;              // of this picture on the film
uniform vec3 spin;                      // of the camera about its right, up and back, rad/s
uniform vec4 lens;                      // half the view, bend, seconds to read all rows, seconds of light
uniform float wide;
uniform vec2 dots, shape;               // pixels across and down; how much wider and higher it is than high
out vec4 result;
void main() {
    vec3 sum = vec3(0.0);
    vec2 pixel = floor(uv * dots);
    for (int k = 0; k < 16; k++) {
        vec2 part = (vec2(k % 4, k / 4) + 0.5) / 4.0;
        vec2 p = (pixel + mix(vec2(-0.09), vec2(1.09), part)) * 2.0 / dots - 1.0;
        float row = (p.y + 1.0) / 2.0;
        p *= shape;
        p *= 1.0 + lens.y * dot(p, p);
        vec3 d = vec3(p * lens.x, -1.0);
        float late = -row * lens.z + (float((k * 7) % 16) / 15.0 - 1.0) * lens.w;
        d += late * cross(spin, d);
        vec2 at = d.xy / -d.z / (lens.x * wide * shape) * 0.5 + 0.5;
        at = clamp(at, 0.5 / (200.0 * shape), 1.0 - 0.5 / (200.0 * shape));
        sum += texture(film, corner + at * size).rgb;
    }
    vec2 o = (uv * 2.0 - 1.0) * shape * lens.x;
    result = vec4(sum / 16.0 * pow(1.0 + dot(o, o), -0.9), 1);
}"""


class Eyes(RoomView):
    """The cameras of ``n`` drones. Make, use and close it on one thread."""
    SKY = 1024

    def __init__(self, model, n: int):
        super().__init__(model)
        self.lens = _program(OVER, LENS)
        self.seen = [None] * n                  # per drone: its surroundings, ready to draw
        self.open = [None] * n                  # its own patch of open ground
        self._own_parts()
        self._make_film()
        self.some_orders = gl.glGenBuffers(1)
        self.mapped = MapPictures(_program, MANY) if hw.MAP_CELL else None

    # ---- the drone's own parts ------------------------------------------------ #
    def _own_parts(self):
        """What it may see of itself. The target is not a real thing, so it is not there,
        and the propellers are the blur they are in flight."""
        self.own_places, self.own_rows, ranges, corners = self.drone_parts(
            propellers=False, blur=((0.03, 0.03, 0.03), BLADES))
        self.own = _Batch()
        self.own.fill(self.own_rows, ranges, corners)

    # ---- where each drone is ---------------------------------------------------- #
    def enter(self, i: int, room):
        """Drone ``i`` starts a flight in ``room``. Drawings stay with their room, and are
        made again when it has become another one."""
        view = getattr(room, "drawing", None)
        if view is None or view.key != room.key:
            self.context.make_current()
            view = room.drawing = self._ready(view, *self._describe(room))
            view.key = room.key
        self.seen[i] = view

    def outside(self, i: int, data, light: float, rng):
        """Drone ``i`` starts a flight over open ground. ``light``: 0 dull, 1 bright."""
        self.context.make_current()
        m, pictures = self.model, self.parts.pictures
        want = conditions.CONDITIONS[DAYLIGHT[int(rng.integers(len(DAYLIGHT)))]]
        around = (0, 0, 0, -1)                  # pictures laid on from the side a surface faces

        def dressed(names):
            return _material(["scan", [names[int(rng.integers(len(names)))]],
                              {"size": rng.uniform(1.0, 3.0), "value": rng.uniform(0.6, 1.2)}], pictures)

        first, count = self.starts[0][0][1:]
        place = np.column_stack((np.diag((80.0, 80.0, 0.1)), (0, 0, -0.05)))
        rows, ranges = [_row(place, **dressed(GROUNDS), size=(80, 80, 0.1), grain=around)], [(first, count)]
        for g in range(m.ngeom):
            if not m.body(int(m.geom_bodyid[g])).name.startswith("obstacle") or data.geom_xpos[g, 2] < -10:
                continue
            box = m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
            size = 2 * m.geom_size[g][[0, 1, 2] if box else [0, 0, 1]]
            place = np.column_stack((data.geom_xmat[g].reshape(3, 3) * size, data.geom_xpos[g]))
            rows.append(_row(place, **dressed(SURFACES), size=size, grain=around))
            ranges.append(self.starts[0 if box else 1][0][1:])
        sky = want["view"][0] * (0.5 + light) * np.array(want["view"][1])
        scene = SimpleNamespace(lamps=[], sun=None, sky=sky, glow=math.pi * sky, lamp_glow=np.zeros(3), lumens=hw.LUMENS, night=1.0, lit=False)
        measure(scene)
        if want["sun"]:
            way, strength, colour, _ = want["sun"]
            turn = rng.uniform(-math.pi, math.pi)
            way = np.array((way[0] * math.cos(turn) - way[1] * math.sin(turn),
                            way[0] * math.sin(turn) + way[1] * math.cos(turn), way[2]))
            way /= np.linalg.norm(way)
            wide = SimpleNamespace(plot=(-8.5, -8.5, 8.5, 8.5), top=4.0)
            scene.sun = way, strength * (0.5 + light) * np.array(colour), self._sun_view(wide, way)
        self.seen[i] = self.open[i] = self._ready(self.open[i], scene, rows, ranges)

    def _ready(self, view, scene, rows, ranges):
        """Surroundings ready to draw, in the memory of ``view`` if there is one."""
        if view is None:
            view = SimpleNamespace(batch=_Batch(self.library), shadow=None)
        view.scene = scene
        rows = np.array(rows, np.float32)
        view.batch.fill(rows, ranges)
        # A ball around each thing, to leave out what a camera cannot see.
        order, place = view.batch.all["row"], rows[:, :12].reshape(-1, 3, 4)
        reach = np.array([self.reach[first] for first, _ in ranges], np.float32)
        view.middle = (np.einsum("nij,nj->ni", place[:, :, :3], reach[:, :3]) + place[:, :, 3])[order]
        view.radius = np.linalg.norm(np.linalg.norm(place[:, :, :3], axis=1) * reach[:, 3:], axis=1)[order] * 1.02 + 0.01
        if scene.sun:                           # nothing in it moves, so one shadow picture lasts
            if view.shadow is None:
                view.shadow = _make_shadow(SHADOW, gl.GL_DEPTH_COMPONENT16)
            self._draw_shadow(scene, view.shadow, SHADOW, view.batch)
        return view

    def _draw_seen(self, view, eye, axes):
        """What this camera can see of its surroundings, the near things first; and the drone's own parts."""
        batch, side = view.batch, hw.EYE_HALF * WIDE * np.array((hw.EYE_SHAPE, 1.0))
        there = (view.middle - eye) @ axes          # to the right, up and back
        slack = view.radius[:, None] * np.hypot(1, side)
        seen = (np.abs(there[:, :2]) <= -side * there[:, 2:] + slack).all(1) & (there[:, 2] < view.radius)
        solid = np.flatnonzero(seen[:batch.solid])
        solid = solid[np.argsort((np.linalg.norm(there[solid], axis=1) - view.radius[solid]))]
        clear = batch.solid + np.flatnonzero(seen[batch.solid:])
        orders, kept = batch.orders, (batch.solid, batch.clear)
        batch.orders, batch.solid, batch.clear = self.some_orders, len(solid), len(clear)
        _send(self.some_orders, batch.all[np.concatenate((solid, clear))])
        self._draw_all(batch, self.own)
        batch.orders, (batch.solid, batch.clear) = orders, kept

    # ---- the pictures ------------------------------------------------------------ #
    def _make_film(self):
        down, self.film_wide = -(-MANY // ACROSS), round(FILM * hw.EYE_SHAPE)
        self.film_size = ACROSS * self.film_wide, down * FILM
        self.small_size = ACROSS * hw.EYE_WIDE, down * hw.EYE_SIDE
        self.sharp, self.soft, self.small = gl.glGenFramebuffers(3)
        colour, depth = gl.glGenRenderbuffers(2)
        self.film, small = gl.glGenTextures(2)
        for buffer, kind in ((colour, gl.GL_RGBA16F), (depth, gl.GL_DEPTH_COMPONENT32F)):
            gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, buffer)
            gl.glRenderbufferStorageMultisample(gl.GL_RENDERBUFFER, SAMPLES, kind, *self.film_size)
        for texture, kind, size, smooth in ((self.film, gl.GL_RGBA16F, self.film_size, gl.GL_LINEAR),
                                            (small, gl.GL_RGBA32F, self.small_size, gl.GL_NEAREST)):
            gl.glBindTexture(gl.GL_TEXTURE_2D, texture)
            gl.glTexStorage2D(gl.GL_TEXTURE_2D, 1, kind, *size)
            gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MIN_FILTER, smooth)
            gl.glTexParameteri(gl.GL_TEXTURE_2D, gl.GL_TEXTURE_MAG_FILTER, smooth)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.sharp)
        gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_RENDERBUFFER, colour)
        gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, gl.GL_DEPTH_ATTACHMENT, gl.GL_RENDERBUFFER, depth)
        for buffer, texture in ((self.soft, self.film), (self.small, small)):
            gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, buffer)
            gl.glFramebufferTexture2D(gl.GL_FRAMEBUFFER, gl.GL_COLOR_ATTACHMENT0, gl.GL_TEXTURE_2D, texture, 0)

    def look(self, who, pos, rot, spin, most, lamps, levels):
        """(k, side, wide, 3) how bright each pixel is in red, green and blue, before exposure, top row first. One
        entry per camera: its drone, where that is, which way (body to world) and how fast it
        turns (drone's frame); ``most``: 4 / its exposure, brighter is white anyway; ``lamps`` (k, 2): how
        bright its own lights are; ``levels`` (k, 3): how much light there is, see room_light.sensed."""
        out = [self._some(*(part[a:a + MANY] for part in (who, pos, rot, spin, most, lamps, levels)))
               for a in range(0, len(who), MANY)]
        return np.concatenate(out)

    def _some(self, who, pos, rot, spin, most, lamps, levels):
        self.context.make_current()
        m, camera = self.model, self.model.camera("front").id
        body = m.cam_bodyid[camera]
        offset = m.body_pos[body] + m.cam_pos[camera]
        frame = m.cam_mat0[camera].reshape(3, 3)        # right, up, back in the drone's frame
        half, side, across, wide = hw.EYE_HALF, hw.EYE_SIDE, hw.EYE_WIDE, self.film_wide
        f = 1 / (half * WIDE)
        lens = np.array(((f / hw.EYE_SHAPE, 0, 0, 0), (0, f, 0, 0), (0, 0, (FAR + NEAR) / (NEAR - FAR), 2 * FAR * NEAR / (NEAR - FAR)), (0, 0, -1, 0)))
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.sharp)
        used = self.film_size[0], -(-len(who) // ACROSS) * FILM        # only as much of the film as these need
        gl.glEnable(gl.GL_SCISSOR_TEST)
        gl.glScissor(0, 0, *used)
        gl.glClear(gl.GL_DEPTH_BUFFER_BIT)
        for k, i in enumerate(who):
            spot = (k % ACROSS) * wide, (k // ACROSS) * FILM, wide, FILM
            gl.glViewport(*spot)
            gl.glScissor(*spot)
            axes = rot[k] @ frame
            eye = pos[k] + rot[k] @ offset
            view = np.eye(4)
            view[:3, :3], view[:3, 3] = axes.T, -axes.T @ eye
            places = np.einsum("ij,pjk->pik", rot[k], self.own_places)
            places[:, :, 3] += pos[k]
            self.own_rows[:, :12] = places.reshape(-1, 12)
            self.own.move(self.own_rows)
            view_of, scene = self.seen[i], self.seen[i].scene
            gl.glClearColor(*np.minimum(levels[k, 0] * getattr(scene, "outer", 1.0) * scene.sky, most[k]), 1)
            gl.glClear(gl.GL_COLOR_BUFFER_BIT)
            self.outer = getattr(scene, "outer", 1.0)
            self._draw_far(scene, eye, lens @ view, float(most[k]), levels[k, 0])
            self._light(scene, eye, lens @ view, float(most[k]), view_of.shadow[0] if scene.sun else self.shadow,
                        beams_of(self.light_spots, pos[k:k + 1], rot[k:k + 1], lamps[k:k + 1], scene.lumens), levels[k])
            self._draw_seen(view_of, eye, axes)
        gl.glDisable(gl.GL_SCISSOR_TEST)

        gl.glBindFramebuffer(gl.GL_READ_FRAMEBUFFER, self.sharp)
        gl.glBindFramebuffer(gl.GL_DRAW_FRAMEBUFFER, self.soft)
        gl.glBlitFramebuffer(0, 0, *used, 0, 0, *used, gl.GL_COLOR_BUFFER_BIT, gl.GL_NEAREST)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.small)
        p = self.lens
        gl.glUseProgram(p)
        gl.glActiveTexture(gl.GL_TEXTURE0)
        gl.glBindTexture(gl.GL_TEXTURE_2D, self.film)
        self._set(p, "film", gl.glUniform1i, 0)
        self._set(p, "size", gl.glUniform2f, wide / self.film_size[0], FILM / self.film_size[1])
        self._set(p, "wide", gl.glUniform1f, WIDE)
        self._set(p, "dots", gl.glUniform2f, across, side)
        self._set(p, "shape", gl.glUniform2f, hw.EYE_SHAPE, 1.0)
        gl.glDisable(gl.GL_DEPTH_TEST)
        gl.glBindVertexArray(self.blank)
        for k in range(len(who)):
            x, y = k % ACROSS, k // ACROSS
            gl.glViewport(x * across, y * side, across, side)
            self._set(p, "corner", gl.glUniform2f, x * wide / self.film_size[0], y * FILM / self.film_size[1])
            self._set(p, "spin", gl.glUniform3f, *(frame.T @ spin[k]))
            seconds = hw.eye_time(4.0 / most[k], self.seen[who[k]].scene.lumens)     # `most` is 4 / its exposure
            self._set(p, "lens", gl.glUniform4f, half, hw.EYE_BEND, hw.EYE_READ, seconds)
            gl.glDrawArrays(gl.GL_TRIANGLES, 0, 3)
        gl.glEnable(gl.GL_DEPTH_TEST)
        down = -(-len(who) // ACROSS)
        small = np.empty((down * side, self.small_size[0], 3), np.float32)
        gl.glReadPixels(0, 0, self.small_size[0], down * side, gl.GL_RGB, gl.GL_FLOAT, small)
        tiles = small.reshape(down, side, ACROSS, across, 3).transpose(0, 2, 1, 3, 4).reshape(-1, side, across, 3)
        return tiles[:len(who), ::-1]

    def far(self, maps, who, pos, rot):
        """(k, side, wide) how close the 3D maps say everything in their pictures is, see mapped.py. ``pos``, ``rot``: where
        and how turned the drones believe they are."""
        self.context.make_current()
        m, camera = self.model, self.model.camera("front").id
        offset, frame = m.body_pos[m.cam_bodyid[camera]] + m.cam_pos[camera], m.cam_mat0[camera].reshape(3, 3)
        return self.mapped.look(maps, who, pos + rot @ offset, rot @ frame)
