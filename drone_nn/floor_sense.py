"""What a drone with a camera that looks at the floor has on top of the rest: a laser that measures how high it is, and
how it works out where it is. In the dark it goes by its 3D sensors, see sideways.py. Part of FlightEnv (flight.py), for
drones with hw.FLOOR_SENSE."""

from __future__ import annotations

import math

import numpy as np

from . import hardware as hw
from .sideways import Sideways


class FloorSense:
    def __init__(self, env, place):
        """``place`` (3,): where the laser sits on the drone."""
        self.env, self.place, self.cone = env, place, hw.laser_cone()
        self.sideways = Sideways(env.n, env.depth_pos)
        self.range = np.ones(env.n)             # the laser, 1 = nothing in range
        self.offset = np.zeros(env.n)
        self.due = np.zeros(env.n)              # flight time of the next reading
        self.shining = [None] * env.n           # the lamps and windows of its room, see light_up

    def start(self, i: int, unsure):
        """A new flight. ``unsure``: about its speed. Its 3D sensors have read once already."""
        self.offset[i] = self.env.rng.uniform(-hw.RANGER_OFFSET, hw.RANGER_OFFSET)
        self.due[i] = 0.0
        self.sense(i)
        self.sideways.start(i, unsure)
        self.due[i] = hw.RANGER_SECONDS * self.env.rng.uniform()

    def new_target(self, i: int):
        self.sideways.shift([i], -self.env.estimate.new_target(i)[None])

    def sense(self, i: int):
        """The downward laser, when its next reading is due. It sees the nearest thing
        anywhere in its cone, and holds its last reading until the next one."""
        env = self.env
        if env.time[i] < self.due[i] - 1e-9:
            return
        rot = env.turned(i)
        start, ways = env.pos[i] + rot @ self.place, self.cone @ rot.T
        if env.indoors[i]:
            metres = env.rooms[i].rays(start, ways, hw.RANGER_MAX).min()
        else:
            metres = env.open_rays(i, start, ways, hw.RANGER_MAX)[0].min()
        if metres < hw.RANGER_MAX:
            metres += self.offset[i] + hw.laser_noise(metres) * env.rng.normal()
        self.range[i] = min(max(metres / hw.RANGER_MAX, 0.0), 1.0)
        self.due[i] = max(self.due[i] + hw.RANGER_SECONDS, env.time[i])

    def read(self, who, side):
        """These 3D sensors have a new reading."""
        env = self.env
        self.sideways.read(who, side, env.depth[who, side], (env.pos + env.estimate.pos)[who], env.felt()[who])

    def compare(self, dt: float, who):
        """After a step; ``who``: the drones whose 3D sensors all have a new reading."""
        env = self.env
        self.sideways.wait(dt, *(one[:, 0] for one in env.estimate.flow))
        if len(who):
            place, speed = self.sideways.compare(who, env.light[who])
            env.estimate.pos[who, :2] -= place
            env.estimate.drift[who, :2] -= speed

    def light_up(self, i: int):
        """What shines in drone ``i``'s new surroundings. A window shines most straight ahead, a lamp the same all around:
        as in room_view.py."""
        scene, seen = self.env.scenes[i], (0.21, 0.72, 0.07)
        self.shining[i] = [np.array(part) for part in zip(*(
            (at, way, light @ seen * scene.lumens / (math.pi if way[3] > 0 else 4 * math.pi), back[0] if back else 0.0)
            for at, way, light, *back in scene.lamps))]

    def lux(self, up):
        """(n,) how much light there is on the ground under each drone, its own included."""
        env = self.env
        lux = env.lux() / 2.0
        for i, shining in enumerate(self.shining):
            if not shining or lux[i] >= hw.FLOW_LUX:        # bright enough already
                continue
            at, way, light, back = shining
            mine = way[:, 3] < 0 if env.zone[i] else way[:, 3] >= 0        # only what shines where it is
            if not mine.any():
                continue
            at, way, light, back = at[mine], way[mine], light[mine], back[mine]
            to = at - (*env.pos[i, :2], 0.0)
            front = (way[:, 3] >= 0) | (-(to * way[:, :3]).sum(axis=1) >= -0.03 - back)     # a lamp does not shine through its wall
            far = np.maximum((to ** 2).sum(axis=1), 0.02)
            to = to / np.sqrt(far)[:, None]
            ahead = np.where(way[:, 3] > 0.5, np.maximum(-(to * way[:, :3]).sum(axis=1), 0.0), 1.0)
            here = np.where(way[:, 3] > 0.5, env.levels[i, 0], env.levels[i, 2])
            lux[i] += (light * here * front * ahead * np.maximum(to[:, 2], 0.0) / far).sum()
        up = np.maximum(up, 0.1)
        far = np.maximum(env.pos[:, 2], 0.03) / up
        return lux + env.lamps.level[:, 1] * hw.LAMP_CANDELA[1] * up / far ** 2
