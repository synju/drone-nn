"""The 3D map a drone with a scanner makes of its surroundings, as FAST-LIVO2 keeps one on the real drone: every point the
scanner measures is put where the drone believes it to be, and stays there. The map is cut into small cubes, and each
remembers the last point that fell in it, so it does not grow without end.

The network gets it laid over the camera's picture: for each pixel how far away the map says things are.
"""

from __future__ import annotations

import numpy as np
from OpenGL import GL as gl

from . import hardware as hw

SLOTS = 2 ** 15                         # cubes a drone can remember. Two may share a slot; then the newer one stays
STEP = 0.001                            # m, how finely places are kept


class Maps:
    """Those of ``n`` drones."""

    def __init__(self, n: int):
        self.spots = np.zeros((n, SLOTS, 4), np.int16)      # from where its flight began, in STEPs; 1 = there is one
        self.start = np.zeros((n, 3))
        self.version = np.zeros(n, dtype=int)               # another one each time something changes

    def clear(self, i: int, place):
        """A new flight, that begins at ``place``."""
        self.spots[i], self.start[i] = 0, place
        self.version[i] += 1

    def add(self, who, places, there):
        """``places`` (k, m, 3): points that drones ``who`` (k,) found, ``there`` (k, m): which of them are any."""
        off = places - self.start[who][:, None]
        there = there & (np.abs(off) < 32.0).all(-1)
        row, k = np.nonzero(there)
        off = off[row, k]
        cube = np.floor(off / hw.MAP_CELL).astype(np.int64)
        slot = (cube[:, 0] * 73856093 ^ cube[:, 1] * 19349663 ^ cube[:, 2] * 83492791) % SLOTS
        self.spots[np.asarray(who)[row], slot] = np.column_stack((np.round(off / STEP), np.ones(len(off)))).astype(np.int16)
        self.version[who] += 1

    def points(self, i: int):
        """(k, 3) all that drone ``i`` has, m."""
        spots = self.spots[i]
        return (spots[spots[:, 3] > 0, :3] * STEP + self.start[i]).astype(np.float32)


# Each cube as large as it looks from there, the nearest in front.
SPOT = """#version 430
layout(location = 0) in vec4 spot;
uniform mat4 see;
uniform float large;                    // pixels across for a cube one metre away
out float far;
void main() {
    gl_Position = spot.w > 0.0 ? see * vec4(spot.xyz * %f, 1.0) : vec4(0.0, 0.0, -2.0, 1.0);
    far = gl_Position.w;
    gl_PointSize = clamp(large / max(far, 0.01), 1.0, 40.0);
}""" % STEP
FAR = """#version 430
in float far;
uniform float most;
out vec4 result;
void main() { result = vec4(clamp(1.0 - far / most, 1.0 / 255.0, 1.0), 0, 0, 1); }"""


class MapPictures:
    """Draws maps as cameras would see them, on the graphics card. ``many`` at a time."""

    def __init__(self, program, many: int):
        """``program``: makes one of two texts. The context has to be the current one."""
        self.program = program(SPOT, FAR)
        self.at = {name: gl.glGetUniformLocation(self.program, name) for name in ("see", "large", "most")}
        self.kept = {}                          # per drone: its points on the card, and which version of them
        self.many, self.size = many, (hw.EYE_WIDE, many * hw.EYE_SIDE)
        self.film = gl.glGenFramebuffers(1)
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.film)
        for kind, place in ((gl.GL_R8, gl.GL_COLOR_ATTACHMENT0), (gl.GL_DEPTH_COMPONENT32F, gl.GL_DEPTH_ATTACHMENT)):
            buffer = gl.glGenRenderbuffers(1)
            gl.glBindRenderbuffer(gl.GL_RENDERBUFFER, buffer)
            gl.glRenderbufferStorage(gl.GL_RENDERBUFFER, kind, *self.size)
            gl.glFramebufferRenderbuffer(gl.GL_FRAMEBUFFER, place, gl.GL_RENDERBUFFER, buffer)

    def _points(self, maps, i: int):
        if i not in self.kept:
            vao, buffer = gl.glGenVertexArrays(1), gl.glGenBuffers(1)
            gl.glBindVertexArray(vao)
            gl.glBindBuffer(gl.GL_ARRAY_BUFFER, buffer)
            gl.glBufferData(gl.GL_ARRAY_BUFFER, maps.spots[i].nbytes, None, gl.GL_DYNAMIC_DRAW)
            gl.glEnableVertexAttribArray(0)
            gl.glVertexAttribPointer(0, 4, gl.GL_SHORT, False, 0, None)
            self.kept[i] = [vao, buffer, None]
        kept = self.kept[i]
        gl.glBindVertexArray(kept[0])
        if kept[2] != maps.version[i]:
            kept[2] = int(maps.version[i])
            gl.glBindBuffer(gl.GL_ARRAY_BUFFER, kept[1])
            gl.glBufferSubData(gl.GL_ARRAY_BUFFER, 0, maps.spots[i].nbytes, maps.spots[i])

    def look(self, maps, who, eyes, axes):
        """(k, side, wide) numbers from 0 to 255, top row first: 0 where the map has nothing, 1 at hw.MAP_FAR and
        beyond, 255 right in front. ``eyes`` (k, 3) and ``axes`` (k, 3, 3; right, up and back as columns): the
        cameras, where the drones believe them to be."""
        out = [self._some(maps, *(part[a:a + self.many] for part in (who, eyes, axes))) for a in range(0, len(who), self.many)]
        return np.concatenate(out)

    def _some(self, maps, who, eyes, axes):
        wide, side, half, near = hw.EYE_WIDE, hw.EYE_SIDE, hw.EYE_HALF, 0.02
        lens = np.array(((1 / (half * hw.EYE_SHAPE), 0, 0, 0), (0, 1 / half, 0, 0), (0, 0, -1, -2 * near), (0, 0, -1, 0)))
        gl.glBindFramebuffer(gl.GL_FRAMEBUFFER, self.film)
        gl.glEnable(gl.GL_PROGRAM_POINT_SIZE)
        gl.glUseProgram(self.program)
        gl.glUniform1f(self.at["large"], hw.MAP_CELL * side / 2 / half)
        gl.glUniform1f(self.at["most"], hw.MAP_FAR)
        gl.glEnable(gl.GL_SCISSOR_TEST)
        gl.glClearColor(0, 0, 0, 0)
        for k, i in enumerate(who):
            gl.glViewport(0, k * side, wide, side)
            gl.glScissor(0, k * side, wide, side)
            gl.glClear(gl.GL_COLOR_BUFFER_BIT | gl.GL_DEPTH_BUFFER_BIT)
            self._points(maps, int(i))
            view = np.eye(4)
            view[:3, :3], view[:3, 3] = axes[k].T, -axes[k].T @ (eyes[k] - maps.start[i])
            gl.glUniformMatrix4fv(self.at["see"], 1, True, (lens @ view).astype(np.float32))
            gl.glDrawArrays(gl.GL_POINTS, 0, SLOTS)
        gl.glDisable(gl.GL_SCISSOR_TEST)
        out = np.empty((len(who), side, wide), np.uint8)
        gl.glPixelStorei(gl.GL_PACK_ALIGNMENT, 1)
        gl.glReadPixels(0, 0, wide, len(who) * side, gl.GL_RED, gl.GL_UNSIGNED_BYTE, out)
        return out[:, ::-1]


def rainbow(part):
    """(k, 3) colours, 0 to 255 blue first, for 0 (orange) over yellow, green and light blue to 1 (blue)."""
    hue = 0.5 + 3.5 * np.clip(part, 0.0, 1.0)[:, None]
    return np.round(255 * np.clip(np.abs((hue + (2.0, 4.0, 0.0)) % 6.0 - 3.0) - 1.0, 0.0, 1.0)).astype(np.uint8)
