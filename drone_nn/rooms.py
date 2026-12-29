"""Random rooms for the drones to fly in, shared from a pool that keeps being renewed.

The rooms come from ~/Projects/engine/maker, like those of the Shuffler and the preview
(plan.py and maker.py in ~/Projects/asset-library hand them on). MuJoCo flies the drone;
what it feels of the room (distances, touching, air pushed back by surfaces) is worked out on
the room's own triangles.
"""

from __future__ import annotations

import ctypes
import os
import queue
import sys
import threading

import mujoco
import numpy as np

LIBRARY = os.path.expanduser("~/Projects/asset-library")
if LIBRARY not in sys.path:
    sys.path.append(LIBRARY)

import maker                                            # noqa: E402
import plan                                             # noqa: E402

POOL = 200                  # rooms to choose from
FLIGHTS = 20                # flights in a room before a new one takes its place
FIRST = 8                   # rooms made before the first flight; the others while flying
LIFT = 0.004                # m, so standing on the floor is not touching the room


def _solid_parts(model, body):
    """The convex parts the drone can bump into, as corners in its own frame."""
    data = mujoco.MjData(model)
    start = model.jnt_qposadr[model.body_jntadr[body]]
    data.qpos[start:start + 7] = (0, 0, 0, 1, 0, 0, 0)
    mujoco.mj_kinematics(model, data)
    round_ = np.arange(16) * 2 * np.pi / 16
    parts = []
    for g in range(model.ngeom):
        if model.body_rootid[model.geom_bodyid[g]] != body or not model.geom_contype[g]:
            continue
        kind, size = model.geom_type[g], model.geom_size[g]
        if kind == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[g]
            first = model.mesh_vertadr[mesh]
            spots = model.mesh_vert[first:first + model.mesh_vertnum[mesh]]
        elif kind == mujoco.mjtGeom.mjGEOM_BOX:
            spots = size * np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
        elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
            spots = np.array([(size[0] * np.cos(a), size[0] * np.sin(a), z)
                              for a in round_ for z in (-size[1], size[1])])
        else:
            raise ValueError(f"drone part {g} is a shape rooms.py does not know")
        parts.append(spots @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g])
    return parts


class Pool:
    """Rooms in memory, any of them for any drone. Used up ones are made into new ones by
    a thread. ``seed``: always that one room instead. ``shape``: what they should be like, see
    surroundings.py."""

    def __init__(self, kind: str, rng, seed=None, shape=None):
        self.kind, self.rng, self.shape = kind, rng, shape or {}
        self.fixed = None if seed is None else plan.make(kind, seed, **self.shape)
        if self.fixed:
            return
        self.ready = []
        self.todo, self.made = queue.SimpleQueue(), queue.SimpleQueue()
        for n in range(POOL):
            self._order(None)
        threading.Thread(target=self._work, daemon=True).start()
        while len(self.ready) < FIRST:
            self._collect()

    def _order(self, room):
        self.todo.put((room, int(self.rng.integers(2 ** 53)), self.shape))

    def _work(self):
        try:
            while True:
                room, seed, shape = self.todo.get()
                if room is None:
                    room = plan.make(self.kind, seed, **shape)
                else:
                    room.make(self.kind, seed, **shape)
                room.shape = shape
                self.made.put(room)
        except Exception as problem:            # noqa: BLE001  raised where rooms are taken
            self.made.put(problem)

    def _collect(self):
        room = self.made.get()
        if isinstance(room, Exception):
            raise RuntimeError(f"making rooms went wrong: {room}") from room
        room.flights = room.users = 0
        if room.shape == self.shape:
            self.ready.append(room)
        else:                                   # something else is wanted by now
            self._order(room)

    def want(self, shape):
        """From now on rooms like this. Flights in others are flown to their end."""
        if shape == self.shape:
            return
        self.shape = shape
        if self.fixed:                          # changes when it is moved
            return
        old, self.ready = self.ready, []
        for room in old:
            room.flights = FLIGHTS
            if not room.users:
                self._order(room)

    def take(self):
        if self.fixed:
            return self.fixed
        while not self.ready or not self.made.empty():
            self._collect()
        k = int(self.rng.integers(len(self.ready)))
        room = self.ready[k]
        room.flights += 1
        room.users += 1
        if room.flights >= FLIGHTS:             # nobody new; renewed once it is empty
            self.ready[k] = self.ready[-1]
            self.ready.pop()
        return room

    def leave(self, room):
        if self.fixed:
            return
        room.users -= 1
        if not room.users and room.flights >= FLIGHTS:
            self._order(room)


class Rooms:
    """What ``n`` drones feel of the room each is in. A drone's room may be None."""

    def __init__(self, model, body: int, n: int, rng, seed=None):
        self.rng, self.seed, self.pools, self.shape = rng, seed, {}, {}
        parts = _solid_parts(model, body)
        corners = np.ascontiguousarray(np.concatenate(parts), np.float64)
        starts = np.cumsum([0] + [len(p) for p in parts]).astype(np.int32)
        maker.use()
        self.fast = plan.parts().fast
        self.body = self.fast.new_body(corners.ctypes.data, starts.ctypes.data, len(parts))
        self.rooms = [None] * n
        self.rest = -float(corners[:, 2].min())     # height of the drone standing on the floor
        self.pos, self.rot, self.lift = np.zeros(3), np.zeros(9), np.zeros(4)
        self.at = [a.ctypes.data for a in (self.pos, self.rot, self.lift)]

    def __getitem__(self, i: int):
        return self.rooms[i]

    def renew(self, i: int, kind: str):
        """Put drone ``i`` in a random room from the pool."""
        self.leave(i)
        if kind not in self.pools:
            self.pools[kind] = Pool(kind, self.rng, self.seed, self.shape)
        self.rooms[i] = self.pools[kind].take()
        return self.rooms[i]

    def move(self, seed: int):
        """Another number for the one room all drones share, or the same one afresh."""
        self.seed = seed
        for pool in self.pools.values():
            pool.fixed.make(pool.kind, seed, **self.shape)

    def want(self, shape: dict):
        """What the rooms should be like, see surroundings.py. The one shared room follows at move()."""
        self.shape = shape
        for pool in self.pools.values():
            pool.want(shape)

    def leave(self, i: int):
        room, self.rooms[i] = self.rooms[i], None
        if room is not None:
            self.pools[room.kind].leave(room)

    def look(self, drones, starts, ways, limit: float):
        """How far each ray gets, at most ``limit``, and which piece of the room it meets
        (-1: none). One sensor per entry: ``starts`` (k, 3), ``ways`` (k, rays, 3)."""
        sensors, count = ways.shape[:2]
        rooms = (ctypes.c_void_p * sensors)(*(self.rooms[i].room for i in drones))
        starts, ways = (np.ascontiguousarray(a, np.float64) for a in (starts, ways))
        far, what = np.empty((sensors, count)), np.empty((sensors, count), np.int32)
        self.fast.looks(rooms, starts.ctypes.data, ways.ctypes.data, sensors, count, limit,
                        far.ctypes.data, what.ctypes.data)
        return far, what

    def touches(self, i: int, qpos) -> bool:
        """True when any solid part of the drone is in contact with the room. The floor is
        left to MuJoCo, which the drone can stand on."""
        self.pos[:] = qpos[:3]
        self.pos[2] += LIFT
        mujoco.mju_quat2Mat(self.rot, qpos[3:7])
        return bool(self.fast.touches(self.rooms[i].room, self.body, self.at[0], self.at[1]))

    def below(self, i: int, pos, rot, rotors, limit: float):
        """How far under each propeller the nearest surface is, at most ``limit``."""
        self.pos[:] = pos
        self.rot[:] = rot.ravel()
        self.fast.below(self.rooms[i].room, self.at[0], self.at[1], rotors.ctypes.data,
                        limit, self.at[2])
        return self.lift
