"""The flying task: several drones, each in its own MuJoCo world, stepped together.

Each drone flies in a random room, another one every flight, see rooms.py (or over open
ground, with obstacles if wanted). What it has to do there is a stage of stages.py. Standing
on the floor and touching it gently is fine; touching anything else is a crash.

The motors, battery, scanner, lights and position error behave like the real parts, see
hardware.py. The network only gets what a real drone would know; rewards and crashes use
the truth.

Which drone it is decides what it feels: see drones/, hardware.py and, for one that looks at the floor, floor_sense.py.

Observation (all in the drone's own frame so heading does not matter; 474 numbers for the SUPER, 411 for the Crazyflie):
  0-2    target offset, metres (shortened to 2 m when further)
  3-5    which way is up (0, 0, 1 when level)
  6-8    velocity, m/s / 2
  9-11   rotation speed, rad/s / 5 (as far as its gyroscope reads)
  12     height above the ground, m / 2 (capped at 1)
  13-16  the previous action
  17-20  how fast each motor should be turning by now, 1 = full speed
  21     battery voltage of one cell, (V - 3.7) / 0.5
  22-24  offset to the next spot, the same way as 0-2 (the target again when none comes after)
  then   only for one with a floor sense: how close the downward laser sees something (0 = nothing within 2.9 m, 1 = touching)
  then   1 when its own lights are switched on, 0 when not (not whether they work)
  rest   what is around, pictures of 8 x 8 zones, row by row from the top left (0 = sees nothing, 1 = touching). The SUPER has
         six of its scanner (front, front left, back left, back, back right, front right; 0 is 6 m) and one of the distance
         sensor looking down (0 is 4 m); the Crazyflie six of those sensors (front, back, left, right, up, down)

``pictures`` (n, layers, 80, 100 or 80) is what the drones' cameras last gave the network, 0 to 255: the picture (the SUPER's in
colour, the Crazyflie's grey), what is drawn on it, two upright lines and a red dot on the next spot, and for the SUPER how far
its 3D map says everything in it is, see hardware.eye_marked and mapped.py.

Action (4 numbers, clipped to -1..1, motors m1-m4 as in the drone's XML file):
  -1 = motor off, 0 = a quarter of the hover thrust, +1 = full thrust.
"""

from __future__ import annotations

import math

import mujoco
import numpy as np

from . import hardware as hw
from . import config, surroundings
from .config import MAX_OBSTACLES, PHYSICS_HZ
from .mapped import Maps
from .room_light import RoomLight, choose, sensed
from .rooms import Rooms
from .stages import KEYS, STAGES

NEXT_FROM = 22              # observations: where the next spot is
LIT = 25 + hw.FLOOR_SENSE   # whether its own lights are switched on
DEPTH_FROM = LIT + 1        # observations from here on are distances
PLAIN_FROM = 25 if hw.FLOOR_SENSE else DEPTH_FROM       # and from here on the network takes them as they are
OBS_DIM = DEPTH_FROM + len(hw.DEPTHS) * hw.DEPTH_SIDE ** 2
ACT_DIM = 4

GUST_SECONDS = 0.5          # how quickly gusts change
MAX_HEIGHT = 3.0            # m, highest target
NEXT_REACH = 2.0            # m, furthest a spot to only face appears
NEAR_SCALE = 0.3            # m, how sharply the "near" reward fades
LOST_MARGIN = 3.0           # m past the target distance = flown off
RAYS_SEE = np.array([1, 0, 0, 0, 0, 0], np.uint8)    # geom group 0: floor, obstacles
DOWN = np.array([0.0, 0.0, -1.0])
GENTLE = 0.6, 0.7           # m/s, and how upright, at most and least, to touch the floor
ROUGHLY = 1.0, 0.5          # the same with a dead motor
ROUNDS = 64                 # different rounds of the scanner to choose from
OFF_RPM = 0.15 * hw.MAX_RPM     # slower than this, a motor counts as switched off
STILL = 0.1                 # m/s, slower than this it has come to rest
OUTSIDE = 0.4               # of the flights that start anywhere start in the yard; targets go wherever there is a way
NEAR_WAY = 0.25             # of the flights start close to an open door or window, inside or outside
THROUGH = 0.5               # of the targets close to one are on its other side
ROOM_TRIES = 20             # rooms to try before giving up on one with space to start in
SURFACES = 97               # different reflectances per flight, shared out over what is there
MAX_SPIN = 20.0             # rad/s, the spin penalty stops growing here


def rotations(quat):
    """(n, 4) wxyz quaternions to (n, 3, 3) body-to-world matrices."""
    w, x, y, z = quat.T
    return np.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
    ], axis=1).reshape(-1, 3, 3)


class FlightEnv:
    """``n`` drones. ``step`` restarts any drone whose flight ended and reports it.

    ``room``: the number of the one room they all fly in, for watching. Then there is no
    time limit either; a flight goes on until a crash, a landing or an empty battery. The
    first stage does keep its limit, and every flight then starts from the same place, facing the same way;
    another ``start`` is another place. ``first``: how many
    drones of the same crowd are flown elsewhere, so these take places of their own."""

    def __init__(self, n: int, control_hz: int, settings: dict, seed=None, room=None, start=0, first=0):
        self.n = int(n)
        self.rng = np.random.default_rng(seed)
        self.model = mujoco.MjModel.from_xml_path(config.xml_path())
        self.model.opt.timestep = 1.0 / PHYSICS_HZ
        self.data = [mujoco.MjData(self.model) for _ in range(self.n)]
        self.body = self.model.body("drone").id
        self.mass = float(self.model.body_subtreemass[self.body])   # with everything on it
        self.hover = self.mass * float(-self.model.opt.gravity[2]) / 4.0
        self.rotor_pos = np.array([self.model.site(f"m{k}").pos for k in range(1, 5)]) \
            + (0.0, 0.0, hw.ROTOR_HEIGHT)
        self.floor = self.model.geom("floor").id
        self.rooms = Rooms(self.model, self.body, self.n, self.rng, room)
        self.endless, self.first = room is not None, first
        self.depth_rays = hw.depth_rays()
        self.maps = self.scan_ways = None       # the 3D map of each drone, if it makes one
        if hw.MAP_CELL:
            self.maps, self.scan_ways = Maps(self.n), hw.scan_ways(ROUNDS, self.rng)
        self.power = hw.Power(self.n, 1.0 / PHYSICS_HZ)
        self.lamps = hw.Lamps(self.n)
        self.estimate = hw.Estimate(self.n)
        camera = self.model.camera("front").id          # where it sits on the drone, and its right, up and back
        self.eye_pos = self._on_drone(self.model.cam_bodyid[camera], self.model.cam_pos[camera])
        self.eye_axes = self.model.cam_mat0[camera].reshape(3, 3)
        # Where each sensor sits on the drone: a scanner's pictures are all taken from one point.
        scans, plain = len(hw.SCANS), hw.DEPTHS[len(hw.SCANS):]
        self.depth_pos = np.array([self._place_of(name) for name in (*["scanner"] * scans, *(f"depth_{side}" for side in plain))])
        self.depth_seconds = np.array([hw.SCAN_SECONDS if k < scans else hw.DEPTH_SECONDS for k in range(len(hw.DEPTHS))])
        # Which of them read at the same moment: all of a scanner, else each has its own.
        self.depth_turns = np.array([0] * scans + [k + bool(scans) for k in range(len(plain))])
        # Each obstacle's mocap slot, half height and the radius of a circle around it.
        self.shapes = []
        for k in range(MAX_OBSTACLES):
            body = self.model.body(f"obstacle{k}")
            geom = self.model.geom(int(body.geomadr[0]))
            box = int(geom.type[0]) == mujoco.mjtGeom.mjGEOM_BOX
            radius, half = ((math.hypot(geom.size[0], geom.size[1]), geom.size[2]) if box
                            else (geom.size[0], geom.size[1]))
            self.shapes.append((int(body.mocapid[0]), float(half), float(radius)))
        self.set_control_hz(control_hz)
        n = self.n
        self.stage = np.zeros(n, dtype=int)     # what each drone is flying now
        self.v = {key: np.zeros(n)              # and the values of that stage
                  for key in (*STAGES[0].env, *STAGES[0].rewards)}
        self.apply(settings)

        self.pos = np.zeros((n, 3))
        self.quat = np.zeros((n, 4))
        self.vel = np.zeros((n, 3))         # world frame
        self.spin = np.zeros((n, 3))        # drone frame
        self.target = np.zeros((n, 3))
        self.next = np.zeros((n, 3))        # the spot after the target
        self.dist = np.zeros(n)
        self.prev_action = np.zeros((n, ACT_DIM))
        sensors = len(hw.DEPTHS)
        self.depth = np.zeros((n, sensors, hw.DEPTH_SIDE ** 2))     # 0 = sees nothing
        self.depth_due = np.zeros((n, sensors))
        self.shine = np.zeros((n, SURFACES))    # infrared reflectance of what is around
        self.light = np.zeros(n)            # daylight: 0 dark, 1 5 klux
        self.lumens = np.ones(n)            # what a watt of light in its room stands for
        self.scenes = [None] * n            # the light of its room at full strength, see room_view.py
        self.changing = [None] * n          # and how that changes in this flight, see room_light.py
        self.levels = np.ones((n, 3))       # how much of it there is now: see room_light.sensed
        self.full_glow = np.zeros((n, 2))   # lux from all around at full strength: from outside, and of the lamps
        self.shared = None                  # for watching: the light in the one room, see set_light()
        self.zone = [None] * n              # which part of the plot it is in, see _find_light
        self.eyes = None                    # made when first needed
        self.pictures = np.zeros((n, hw.EYE_LAYERS, hw.EYE_SIDE, hw.EYE_WIDE), np.uint8)
        self.fresh = np.ones(n, dtype=bool)     # whose picture is another one than before
        self.final_pictures = self.pictures     # before any restart, like final_obs
        self.coming = np.zeros_like(self.pictures)      # taken, not with the network yet
        self.taken = np.full(n, np.inf)     # flight time when it arrives
        self.photo_due = np.zeros(n)
        self.gain = np.ones(n)              # the camera's exposure
        self.stripes = np.zeros((n, hw.EYE_WIDE))
        self.obstacles = [[] for _ in range(n)]     # (x, y, radius, top) per drone
        self.indoors = np.zeros(n, dtype=bool)
        self.wind = np.zeros((n, 3))        # steady part, as a fraction of the strength
        self.gust = np.zeros((n, 3))
        self.held = np.zeros(n)             # seconds spent inside the radius so far
        self.grounded = np.zeros(n, dtype=bool)
        self.headroom = np.zeros(n)         # highest place to hover above the start
        self.fault_at = np.full(n, np.inf)  # flight time when a motor gets worse
        self.fault = [(0, 0.0)] * n         # which one, and how much of its thrust it loses
        self.time = np.zeros(n)
        # Totals for the flight in progress.
        self.score = np.zeros(n)
        self.caught = np.zeros(n)           # seconds in the air with the next spot between the two lines
        self.targets = np.zeros(n, dtype=int)
        self.dist_sum = np.zeros(n)
        self.steps = np.zeros(n, dtype=int)
        self.floor_sense = None
        if hw.FLOOR_SENSE:
            from .floor_sense import FloorSense
            self.floor_sense = FloorSense(self, self._place_of("range_down"))
        self.homes, self.same_next = None, False
        if self.endless:
            self._find_homes(room, start)
        for i in range(n):
            self._start(i)
        self._first_pictures(range(n))

    def _on_drone(self, body: int, pos):
        """A place on a part of the drone, from its middle."""
        return pos + (0.0 if body == self.body else self.model.body_pos[body])

    def _place_of(self, name: str):
        site = self.model.site(name).id
        return self._on_drone(self.model.site_bodyid[site], self.model.site_pos[site])

    def set_control_hz(self, hz: int):
        self.substeps = max(1, round(PHYSICS_HZ / int(hz)))
        self.dt = self.substeps / PHYSICS_HZ

    def apply(self, settings: dict):
        """Take new task settings and reward weights (safe while flying)."""
        self.env = dict(settings["env"])
        self.chosen = KEYS.index(self.env["stage"])
        self.lines = hw.eye_lines(self.env["center_lines"])
        self.values = settings["stages"]
        self.rooms.want(surroundings.shape(self.env))
        for i in range(self.n):
            self._adopt(i)

    def _adopt(self, i: int):
        """Take the values of the stage drone ``i`` is flying."""
        for section in self.values[KEYS[self.stage[i]]].values():
            for key, value in section.items():
                self.v[key][i] = value

    def _find_homes(self, room: int, start: int):
        """Where each drone starts in the first stage. Must come before anything else in a
        freshly made room, so the same numbers give the same places."""
        here = self.rooms.renew(0, self.env["surroundings"])
        here.spot(gap=99.0, tries=20000 * start)    # finds nothing, only moves the dice on
        here.rng.seed(f"start {room} {start}")
        turns = np.random.default_rng((room, start)).uniform(-math.pi, math.pi, self.first + self.n)
        homes = [(np.array(self._start_place(i % self.n, STAGES[0], False)), turn)
                 for i, turn in enumerate(turns)]
        self.homes = homes[self.first:]
        nexts = [self._near(i % self.n, np.array([*place[:2], hw.HOVER_HEIGHT])) for i, (place, _) in enumerate(homes)]
        self.home_nexts = nexts[self.first:]

    def keep_next(self, on: bool):
        """For watching the first stage: the next spot in one place every flight, or a random one."""
        self.same_next = on
        for i in range(self.n):
            if STAGES[self.stage[i]].goal == "above":
                self.next[i] = self._pick_next(i)

    def set_lamps(self, wanted):
        """For watching: the drones' two lights, see Lamps.wanted."""
        self.lamps.wanted = wanted
        self.lamps.step(0.0, self.time, self.power.volts, self.lux(), self.rng)

    def move(self, room: int, start: int):
        """Everyone to another room, or to another start in the same one."""
        self.rooms.move(room)
        self._find_homes(room, start)
        self.restart()

    def restart(self):
        """Every drone starts a new flight."""
        for i in range(self.n):
            self._start(i)
        self._first_pictures(range(self.n))

    # ---- starting a flight ---------------------------------------------- #
    def _start(self, i: int):
        rng, d = self.rng, self.data[i]
        mujoco.mj_resetData(self.model, d)
        self.stage[i] = self.chosen
        if self.chosen and 100.0 * rng.uniform() < self.env["practise"]:
            self.stage[i] = rng.integers(self.chosen)
        self._adopt(i)
        stage = STAGES[self.stage[i]]
        rough = stage.start == "rough" and rng.uniform() < 0.5
        flying = rough or stage.start == "air"
        if self.homes and stage.goal == "above":
            place, yaw = self.homes[i]
        else:
            place, yaw = self._start_place(i, stage, flying), rng.uniform(-math.pi, math.pi)
        d.qpos[:3] = place
        lean = rng.uniform(0.0, math.radians(35.0 if rough else 5.0)) * flying
        lean_dir = rng.uniform(-math.pi, math.pi)
        turn, tip, quat = np.zeros(4), np.zeros(4), np.zeros(4)
        mujoco.mju_axisAngle2Quat(turn, np.array([0.0, 0.0, 1.0]), yaw)
        mujoco.mju_axisAngle2Quat(
            tip, np.array([math.cos(lean_dir), math.sin(lean_dir), 0.0]), lean)
        mujoco.mju_mulQuat(quat, tip, turn)
        d.qpos[3:7] = quat
        if flying:
            fast = 1.0 if rough else 0.1
            d.qvel[:3] = rng.uniform(-fast, fast, 3)
            d.qvel[3:6] = rng.uniform(-2.0 * fast, 2.0 * fast, 3)
        self._read(i)
        self.time[i] = 0.0
        self.power.start(i, self.hover if flying else 0.0, rng)
        self.grounded[i] = not flying
        self._plan_fault(i, stage)
        unsure = self.estimate.start(i, self.pos[i, 2], rng)
        self._place_obstacles(i)
        self.shine[i] = rng.uniform(*hw.DEPTH_SHINE, SURFACES)
        self.light[i] = rng.uniform()
        self.depth_due[i] = 0.0
        if self.maps:                           # the scanner has been on for a while
            self.maps.clear(i, self.pos[i])
            for _ in range(hw.MAP_BEFORE - 1):
                self.depth_due[i, :len(hw.SCANS)] = 0.0
                self._look([i])
            self.depth_due[i] = 0.0
        self._look([i])
        if self.floor_sense:
            self.floor_sense.start(i, unsure)
        # From here on every sensor reads at its own moments.
        self.depth_due[i] = self.depth_seconds * rng.uniform(size=self.depth_turns[-1] + 1)[self.depth_turns]

        heading = rng.uniform(-math.pi, math.pi)
        self.wind[i] = rng.uniform(0.3, 1.0) * np.array(
            [math.cos(heading), math.sin(heading), 0.0])
        self.gust[i] = 0.0
        self.prev_action[i] = 0.0 if flying else -1.0
        self.score[i] = self.dist_sum[i] = self.caught[i] = 0.0
        self.targets[i] = self.steps[i] = 0
        self.stripes[i] = rng.uniform(-0.0004, 0.0004, hw.EYE_WIDE)
        self._enter(i)
        self._light_up(i)
        self._set_target(i, self._pick(i, self.pos[i]))

    def _plan_fault(self, i: int, stage):
        """Which motor gets worse in this flight, when, and by how much."""
        rng, weak = self.rng, self.v["weak_motor"][i] / 100.0
        self.fault_at[i] = np.inf
        if stage.goal == "fall":
            self.fault_at[i], loss = rng.uniform(0.3, 1.5), 1.0
        elif weak and rng.uniform() < 0.8:      # from the start, or some time later
            loss = weak * rng.uniform(0.2, 1.0)
            self.fault_at[i] = (rng.uniform() < 0.5) * rng.uniform(
                0.0, 0.5 * self.v["flight_time"][i])
        else:
            return
        self.fault[i] = int(rng.integers(4)), loss

    def _start_place(self, i: int, stage, flying: bool):
        """Where the flight starts: on the floor or in the air, somewhere free."""
        kind, rng, rest = self.env["surroundings"], self.rng, self.rooms.rest
        self.indoors[i] = kind != "open"
        if not self.indoors[i]:
            self.rooms.leave(i)
            self.headroom[i] = MAX_HEIGHT
            return 0.0, 0.0, rng.uniform(0.8, 2.0) if flying else rest
        for _ in range(ROOM_TRIES):
            room = self.rooms.renew(i, kind)
            if flying and not stage.lands:
                place = room.near_way(0.5, 2.0, hw.START_CLEARANCE) if room.rng.random() < NEAR_WAY else None
                if place is None:
                    place = room.spot(lowest=0.5, highest=2.0, gap=hw.START_CLEARANCE, body=hw.BODY, outside=OUTSIDE)
                if place is not None:
                    return place
                continue
            place = self._floor_place(i)
            if place is None:
                continue
            over = room.rays(place + (0.0, 0.0, hw.TOP), [(0.0, 0.0, 1.0)], 4.0)[0] + place[2]
            self.headroom[i] = min(over - hw.TOP_CLEARANCE, 2.0)
            if self.headroom[i] < hw.HEADROOM:
                continue
            if flying:                          # above a place to land on
                place[2] = rng.uniform(hw.LANDS_FROM, min(self.headroom[i], 1.8))
            return place
        raise RuntimeError("no room had space for the drone to start in")

    def _floor_place(self, i: int, near=None, reach=0.0):
        """A free place on the floor, in plain view of ``near``. None if there is none."""
        room = self.rooms[i]
        for _ in range(10):
            low, high = hw.FLOOR_CLEARANCE + 0.001, hw.FLOOR_CLEARANCE + 0.02
            place = room.near_way(low, high, hw.FLOOR_CLEARANCE) if near is None and room.rng.random() < NEAR_WAY else None
            if place is None:
                place = room.spot(near, reach, low, high, hw.FLOOR_CLEARANCE, body=hw.BODY, outside=OUTSIDE)
            if place is None:
                return None
            place[2] = self.rooms.rest
            if not self.rooms.touches(i, (*place, 1.0, 0.0, 0.0, 0.0)):
                return place
        return None

    def _place_obstacles(self, i: int):
        """Stand a random choice of obstacles around the start. mj_resetData has just
        put them all back under the ground."""
        rng, d = self.rng, self.data[i]
        if self.indoors[i]:                 # the room has plenty in it
            self.obstacles[i] = []
            return
        area = 1.0 + 2.0 * float(self.v["target_distance"][i])
        self.obstacles[i] = []
        count = min(int(self.env["obstacles"]), MAX_OBSTACLES)
        for k in rng.permutation(MAX_OBSTACLES)[:count]:
            slot, half, radius = self.shapes[k]
            near = radius + hw.START_CLEARANCE
            away = math.sqrt(rng.uniform(near ** 2, max(area, near + 0.5) ** 2))
            side, turn = rng.uniform(-math.pi, math.pi, 2)
            x, y = away * math.cos(side), away * math.sin(side)
            d.mocap_pos[slot] = (x, y, half)
            d.mocap_quat[slot] = (math.cos(turn / 2), 0.0, 0.0, math.sin(turn / 2))
            self.obstacles[i].append((x, y, radius, 2.0 * half))
        mujoco.mj_kinematics(self.model, d)     # so the scanner sees them right away

    def _blocked(self, i: int, point) -> bool:
        """True when ``point`` is inside or right next to an obstacle."""
        return any(point[2] < top + hw.TARGET_CLEARANCE
                   and math.hypot(point[0] - x, point[1] - y) < radius + hw.TARGET_CLEARANCE
                   for x, y, radius, top in self.obstacles[i])

    def _pick(self, i: int, here):
        """A random free target within the target distance of a place."""
        reach, goal = float(self.v["target_distance"][i]), STAGES[self.stage[i]].goal
        start, here = here, here.copy()
        if goal in ("above", "height", "fall"):
            here[2] = {"above": hw.HOVER_HEIGHT, "fall": self.rooms.rest}.get(goal) \
                or self.rng.uniform(hw.MIN_HEIGHT, self.headroom[i])
            return here
        here[2] = max(here[2], hw.MIN_HEIGHT)      # the view from just above the floor
        if goal == "land":
            point = self._floor_place(i, here, reach) if self.indoors[i] else None
            if point is None:                   # straight down is always free
                point = here
                point[2] = self.rooms.rest
            return point
        if self.indoors[i]:
            point = self._hidden(i, here, reach) if goal == "behind" else self.rooms[i].through(here, reach, hw.TARGET_CLEARANCE, hw.BODY) if self.rng.uniform() < THROUGH else None
            if point is None:
                point = self.rooms[i].spot(here, reach, hw.MIN_HEIGHT, MAX_HEIGHT, hw.TARGET_CLEARANCE, hw.BODY)
            return here if point is None else point     # hemmed in: staying put is safest
        for _ in range(50):
            way = self.rng.normal(size=3)
            way /= np.linalg.norm(way) + 1e-9
            point = start + way * self.rng.uniform(min(0.2, reach), reach)
            point[2] = np.clip(point[2], hw.MIN_HEIGHT, MAX_HEIGHT)
            if not self._blocked(i, point):
                break
        else:                                   # hemmed in: straight above is safest
            point = start.copy()
            point[2] = MAX_HEIGHT
        return point

    def _pick_next(self, i: int):
        """What comes after the target: the next one, or where the drone only hovers a random
        spot nearby to face. The target itself when nothing does."""
        goal, here = STAGES[self.stage[i]].goal, self.target[i]
        if goal in ("land", "fall"):
            return here.copy()
        if goal in ("points", "behind"):
            return self._pick(i, here)
        if self.homes and self.same_next and goal == "above":
            return self.home_nexts[i].copy()
        return self._near(i, here)

    def _near(self, i: int, here):
        """A random free spot nearby, not right above or below."""
        if self.indoors[i]:
            for _ in range(10):
                point = self.rooms[i].spot(here, NEXT_REACH, hw.MIN_HEIGHT, MAX_HEIGHT, hw.TARGET_CLEARANCE, hw.BODY)
                if point is not None and math.hypot(*(point - here)[:2]) >= hw.NEXT_NEAREST:
                    return point
        turn, far = self.rng.uniform(-math.pi, math.pi), self.rng.uniform(hw.NEXT_NEAREST, NEXT_REACH)
        return np.array([here[0] + far * math.cos(turn), here[1] + far * math.sin(turn),
                         self.rng.uniform(hw.MIN_HEIGHT, self.headroom[i])])

    def _hidden(self, i: int, here, reach: float):
        """A point that cannot be seen from here, but can from a place that can."""
        room = self.rooms[i]
        for _ in range(30):
            corner = room.spot(here, reach, hw.MIN_HEIGHT, MAX_HEIGHT, hw.TARGET_CLEARANCE, hw.BODY)
            point = None if corner is None else room.spot(
                corner, reach, hw.MIN_HEIGHT, MAX_HEIGHT, hw.TARGET_CLEARANCE, hw.BODY)
            if point is None:
                continue
            way = point - here
            far = np.linalg.norm(way)
            if 0.5 < far <= reach and room.rays(here, [way / far], far)[0] < far:
                return point
        return None

    def _set_target(self, i: int, point):
        self.target[i] = point
        if self.floor_sense:
            self.floor_sense.new_target(i)
        self.dist[i] = np.linalg.norm(point - self.pos[i])
        self.held[i] = 0.0
        self.next[i] = self._pick_next(i)

    def _read(self, i: int):
        d = self.data[i]
        self.pos[i] = d.qpos[:3]
        self.quat[i] = d.qpos[3:7]
        # A free joint's linear velocity is in the world frame, its angular velocity
        # in the body's own frame.
        self.vel[i] = d.qvel[:3]
        self.spin[i] = d.qvel[3:6]

    def turned(self, i: int):
        """(3, 3) drone ``i``'s own axes in the world."""
        return rotations(self.quat[i:i + 1])[0]

    def open_rays(self, i: int, start, ways, limit: float):
        """Over open ground: how far each ray gets, at most ``limit``, and what it meets."""
        count = len(ways)
        what, far = np.zeros(count, np.int32), np.zeros(count)
        mujoco.mj_multiRay(self.model, self.data[i], start, ways.ravel(), RAYS_SEE, True,
                           -1, what, far, None, count, limit)
        far[far < 0] = limit
        return far, what

    def _look(self, drones):
        """New pictures from the scanner and the distance sensors of ``drones`` that are due one. Returns the drones whose
        first sensor had one: once per round of them all."""
        drones = np.asarray(drones)
        row, side = np.nonzero(self.time[drones, None] >= self.depth_due[drones] - 1e-9)
        if not len(row):
            return row
        who = drones[row]
        rot = rotations(self.quat[who])
        starts = self.pos[who] + np.einsum("kij,kj->ki", rot, self.depth_pos[side])
        rays, scans = self.depth_rays[side], side < len(hw.SCANS)
        if scans.any():                         # never the same way twice
            rays[scans] = self.scan_ways[self.rng.integers(ROUNDS), side[scans]]
        ways = np.einsum("kij,kzrj->kzri", rot, rays)
        for part in (scans, ~scans):
            if part.any():
                limit = hw.SCAN_REACH if part is scans else hw.DEPTH_MAX
                far, what = self._reach(who[part], starts[part], ways[part].reshape(part.sum(), -1, 3), limit)
                far = far.reshape(-1, *ways.shape[1:3])
                if part is scans:
                    read = hw.scan_read(far, self.rng)
                    seen = hw.scan_pictures(read)
                    self._map(who[part], self.depth_pos[side[part]], rays[part].reshape(len(read), -1, 3), read.reshape(len(read), -1))
                else:
                    shine = np.take_along_axis(self.shine[who[part]], what % SURFACES, 1).reshape(far.shape)
                    seen = hw.depth_pictures(far, shine, ways[part], self.light[who[part]], self.rng)
                self.depth[who[part], side[part]] = seen
        self.depth_due[who, side] = np.maximum(self.depth_due[who, side] + self.depth_seconds[side], self.time[who])
        if self.floor_sense:
            self.floor_sense.read(who, side)
        return who[side == 0]

    def _map(self, who, places, ways, read):
        """The points of the scanner go into the drones' maps, where they believe those to be. All seen from the drone:
        ``places`` (k, 3) of the scanner, ``ways`` (k, m, 3), ``read`` (k, m) how far each point is."""
        there = np.isfinite(read)
        points = places[:, None] + ways * np.where(there, read, 0.0)[..., None]
        points = np.einsum("kij,kmj->kmi", self.felt()[who], points) + (self.pos + self.estimate.pos)[who][:, None]
        self.maps.add(who, points, there)

    def _reach(self, who, starts, lines, limit: float):
        """How far each ray of these drones gets, at most ``limit``, and what it meets."""
        far, what = np.empty(lines.shape[:2]), np.empty(lines.shape[:2], np.int32)
        inside = np.flatnonzero(self.indoors[who])
        if len(inside):
            far[inside], what[inside] = self.rooms.look(who[inside], starts[inside], lines[inside], limit)
        for k in np.flatnonzero(~self.indoors[who]):
            far[k], what[k] = self.open_rays(who[k], starts[k], lines[k], limit)
        return far, what

    def _enter(self, i: int):
        """Show drone ``i``'s camera its new surroundings."""
        if self.eyes is None:
            from .eyes import Eyes
            self.eyes = Eyes(self.model, self.n)
        if self.indoors[i]:
            self.eyes.enter(i, self.rooms[i])
        else:
            self.eyes.outside(i, self.data[i], self.light[i], self.rng)

    def _light_up(self, i: int):
        """How bright it is around drone ``i`` in its new surroundings, and whether that takes its own lights."""
        scene = self.eyes.seen[i].scene
        self.scenes[i], self.lumens[i] = scene, scene.lumens
        self.zone[i] = None
        if self.floor_sense:
            self.floor_sense.light_up(i)
        self._find_light(i)
        if self.endless:                        # everyone who watches sees the same
            self.changing[i] = None
            self.levels[i] = sensed(scene, self.shared or (1.0, float(scene.lit), 0.0))
        else:
            kind = choose(self.rng, self.env["room_light"], self.env["odd_light"]) if self.indoors[i] else "steady"
            changing = RoomLight(kind, scene, bool(self.env["time_of_day"]), self.rng)
            self.changing[i] = changing if changing.changes else None
            self.levels[i] = sensed(scene, changing.now)
        self.lamps.start(i, self.lux()[i], self.env["lamp_failure"] / 100.0,    # what falls on things, and what they give back
                         0.5 * self.v["flight_time"][i], self.rng)
        level = self.lamps.step(0.0, self.time, self.power.volts, self.lux(), self.rng)
        self.power.lamp_amps[i] = hw.LAMP_AMPS * level[i].sum()

    def _find_light(self, i: int):
        """How much light there is all around drone ``i`` at full strength: in the building, in the garage or
        the shed, or outside, where there is far more of it."""
        scene, (x, y, z), zone = self.scenes[i], self.pos[i], -1
        areas, rooms = getattr(scene, "areas", ((), 0))
        for k, ((x0, y0, x1, y1), (_, top), _) in enumerate(areas):
            if x0 < x < x1 and y0 < y < y1 and z < top:
                zone = max(k - rooms + 1, 0)    # 0: the building, all its rooms alike
                break
        if not areas:                           # open ground
            zone = 0
        if zone == self.zone[i]:
            return
        self.zone[i] = zone
        if zone == 0:
            self.full_glow[i] = scene.lux_day / 2.0, scene.lux_lamp / 2.0
        else:                                   # the sky alone: enough to see by, and the sun is not everywhere
            part = 1.0 if zone < 0 else areas[rooms + zone - 1][2][2]
            self.full_glow[i] = part * scene.outer * scene.lumens * float(scene.outdoors @ (0.21, 0.72, 0.07)) / 2.0, 0.0

    def set_light(self, now):
        """For watching: the light in the one room as it is now, (day, lamp, flash) of room_light.py."""
        self.shared = now
        for i, scene in enumerate(self.scenes):
            self.levels[i] = sensed(scene, now)

    def lux(self):
        """(n,) how much light falls on things around each drone, its own left out."""
        return 2.0 * (self.full_glow * self.levels[:, [0, 2]]).sum(axis=1)

    def close(self):
        if self.eyes is not None:
            self.eyes.close()
            self.eyes = None

    def _photograph(self, who, most):
        return self.eyes.look(who, self.pos[who], rotations(self.quat[who]), self.spin[who], most,
                              self.lamps.level[who], self.levels[who])

    def _in_view(self, spots):
        """(n, 2) where these are in each camera's picture, see hardware.eye_spot."""
        way = np.einsum("nji,nj->ni", rotations(self.quat), spots - self.pos) - self.eye_pos
        return hw.eye_spot(way @ self.eye_axes)

    def dots(self):
        """(n, 3) where the red dots are: exactly on the next spots. But in the stage for a real drone, in every
        flight of it, they are off by as much as the drone is wrong about where and how it is."""
        if not STAGES[self.chosen].draws_itself:
            return self.next.copy()
        way = np.einsum("nji,nj->ni", self.felt(), self.next - self.pos - self.estimate.pos)
        return self.pos + np.einsum("nij,nj->ni", rotations(self.quat), way)

    def _marked(self, who, pictures):
        """With the lines and the dot."""
        far = self.eyes.far(self.maps, who, (self.pos + self.estimate.pos)[who], self.felt()[who]) if self.maps else None
        return hw.eye_marked(pictures, self._in_view(self.dots())[who], self.lines, far)

    def _first_pictures(self, drones):
        """The camera has been on for a while when a flight starts: its exposure is right."""
        who = np.asarray(drones)
        light, lumens = self._photograph(who, np.full(len(who), 1000.0)), self.lumens[who]
        gain = 1.0 / np.maximum(light.mean(axis=(1, 2)) @ hw.EYE_GREYS, 1e-6)
        for _ in range(12):
            gain = hw.eye_gain(light, gain, lumens, 0.7)
        self.gain[who] = gain
        self.fresh = self.fresh.copy()
        self.fresh[who] = True
        self.pictures[who] = self._marked(who, hw.eye_pictures(light, gain, lumens, self.stripes[who], self.rng))
        self.taken[who] = np.inf
        self.photo_due[who] = hw.EYE_SECONDS * self.rng.uniform(size=len(who))

    def _watch(self):
        """Hand over the pictures that arrive now, and take those that are due."""
        here = self.time >= self.taken - 1e-9
        self.pictures[here] = self.coming[here]
        self.fresh = here
        self.taken[here] = np.inf
        who = np.flatnonzero(self.time >= self.photo_due - 1e-9)
        if len(who):
            gain, lumens = self.gain[who], self.lumens[who]
            light = self._photograph(who, 4.0 / gain)
            self.coming[who] = self._marked(who, hw.eye_pictures(light, gain, lumens, self.stripes[who], self.rng))
            self.gain[who] = hw.eye_gain(light, gain, lumens)
            self.taken[who] = self.photo_due[who] + hw.EYE_DELAY
            self.photo_due[who] = np.maximum(self.photo_due[who] + hw.EYE_SECONDS, self.time[who])

    def _ground_effect(self, rot):
        """(n, 4) lift factor per propeller: more than 1 close above a surface."""
        lift = np.ones((self.n, 4))
        for i in range(self.n):
            if self.indoors[i]:
                under = self.rooms.below(i, self.pos[i], rot[i], self.rotor_pos,
                                         hw.GROUND_REACH)
                height = np.maximum(under, hw.GROUND_NEAREST)
                lift[i] += (under < hw.GROUND_REACH) * hw.GROUND_GAIN \
                    * (hw.PROP_RADIUS / (4 * height)) ** 2
                continue
            if self.pos[i, 2] > hw.GROUND_REACH and not self.obstacles[i]:
                continue
            rotors = self.pos[i] + self.rotor_pos @ rot[i].T
            for k in range(4):
                below = mujoco.mj_ray(self.model, self.data[i], rotors[k], DOWN,
                                      RAYS_SEE, True, -1, None)
                if 0 <= below < hw.GROUND_REACH:
                    height = max(below, hw.GROUND_NEAREST)
                    lift[i, k] += hw.GROUND_GAIN * (hw.PROP_RADIUS / (4 * height)) ** 2
        return lift

    # ---- observing ------------------------------------------------------ #
    def felt(self):
        """How the drones think they are turned: off by a small rotation (about their own axes)."""
        x, y, z = self.estimate.tilt.T
        o = np.zeros(self.n)
        return rotations(self.quat) @ (np.eye(3) + np.stack(
            [o, -z, y, z, o, -x, -y, x, o], axis=1).reshape(-1, 3, 3))

    def observe(self):
        """What the drones think is going on."""
        error, rng = self.estimate, self.rng
        rot = self.felt()
        pos = self.pos + error.pos
        vel = self.vel + error.vel(self.vel)
        spin = np.clip(self.spin + hw.SPIN_JITTER * rng.normal(size=self.spin.shape),
                       -hw.SPIN_MOST, hw.SPIN_MOST)

        def to_body(v):                     # R transposed times v, per drone
            return np.einsum("nji,nj->ni", rot, v)

        def way_to(point):
            offset = to_body(point - pos)
            far = np.linalg.norm(offset, axis=1, keepdims=True)
            return offset * np.minimum(1.0, 2.0 / np.maximum(far, 1e-6))

        return np.concatenate([
            way_to(self.target),
            rot[:, 2, :],                   # world up, seen from the drone
            to_body(vel) / 2.0,
            spin / 5.0,
            np.minimum(pos[:, 2:3] / 2.0, 1.0),
            self.prev_action,
            self.power.guess / hw.MAX_RPM,
            (self.power.volts[:, None] / hw.CELLS - 3.7) / 0.5,
            way_to(self.next),
            *([1.0 - self.floor_sense.range[:, None]] if self.floor_sense else []),
            self.lamps.lit.any(axis=1)[:, None],         # switched on, which does not say that they work
            self.depth.reshape(self.n, -1),
        ], axis=1).astype(np.float32)

    # ---- stepping ------------------------------------------------------- #
    def thrusts(self, action):
        """-1..1 to the newtons asked of each motor, with 0 at hover."""
        return self.hover + np.where(
            action < 0, action * self.hover, action * (hw.THRUST_MAX - self.hover))

    def limited(self):
        """(n,) whether a flight that is being watched has a time limit."""
        return np.array([STAGES[k].goal == "above" for k in self.stage])

    def step(self, action):
        """Fly one decision. Returns (obs, reward, terminated, truncated, final_obs,
        finished): ``obs`` is after any restart, ``final_obs`` before it, ``finished``
        lists the flights that ended."""
        n, dt = self.n, self.dt
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)

        fade = dt / GUST_SECONDS
        self.gust += -fade * self.gust + 0.3 * math.sqrt(2 * fade) \
            * self.rng.normal(size=(n, 3))
        air = self.v["wind"][:, None] * (self.wind + self.gust)
        # Drag differs along the drone's own axes.
        rot = rotations(self.quat)
        push = np.einsum("nij,nj->ni", rot,
                         hw.DRAG * np.einsum("nji,nj->ni", rot, air - self.vel))
        # Turning propellers resist being tipped over.
        carried = self.power.momentum()
        tip = np.stack([-self.spin[:, 1] * carried, self.spin[:, 0] * carried,
                        np.zeros(n)], axis=1)
        for i in np.flatnonzero(self.time >= self.fault_at):
            self.power.fail(i, *self.fault[i])
            self.fault_at[i] = np.inf
        lift = self._ground_effect(rot)
        for i, changing in enumerate(self.changing):
            if changing is not None:
                changing.step(dt)
                self.levels[i] = sensed(self.scenes[i], changing.now)
        self.power.lamp_amps = hw.LAMP_AMPS * self.lamps.step(dt, self.time, self.power.volts, self.lux(), self.rng).sum(axis=1)
        thrust, twist = self.power.step(self.thrusts(action), self.substeps)
        thrust = lift * thrust
        self.estimate.step(dt, self.pos[:, 2], self.vel, self.floor_sense and self.floor_sense.lux(rot[:, 2, 2]), self.rng)
        self.time += dt

        touched = np.zeros(n, dtype=bool)
        for i, d in enumerate(self.data):
            d.xfrc_applied[self.body, :3] = push[i]
            hard, upright = ROUGHLY if STAGES[self.stage[i]].goal == "fall" else GENTLE
            for s in range(self.substeps):
                speed = np.linalg.norm(d.qvel[:3])
                d.ctrl[:] = thrust[s, i]
                d.xfrc_applied[self.body, 3:] = rot[i] @ (tip[i] + (0.0, 0.0, twist[s, i]))
                mujoco.mj_step(self.model, d)
                self.grounded[i] = d.ncon > 0       # only the drone can touch anything
                if d.ncon:
                    touched[i] |= bool(speed > hard or d.xmat[self.body, 8] < upright
                                       or (d.contact.geom != self.floor).all(axis=1).any())
                if self.indoors[i] and not touched[i]:
                    touched[i] = self.rooms.touches(i, d.qpos)
            self._read(i)
            if self.floor_sense:
                self.floor_sense.sense(i)
            self._find_light(i)
        self.touched = touched                  # hit something too hard, for the preview's sound
        read = self._look(range(n))
        if self.floor_sense:
            self.floor_sense.compare(dt, read)
        self._watch()
        self.steps += 1

        old_dist = self.dist
        self.dist = np.linalg.norm(self.target - self.pos, axis=1)
        self.dist_sum += self.dist
        rot = rotations(self.quat)
        up = rot[:, 2, 2]
        w = self.v
        inside = self.dist <= w["reach_radius"]
        lands = np.array([STAGES[k].lands for k in self.stage])
        # Landed: standing still on the floor with every motor off.
        inside &= ~lands | (self.grounded & (self.power.rpm.max(axis=1) < OFF_RPM)
                            & (np.linalg.norm(self.vel, axis=1) < STILL))
        self.held = np.where(inside, self.held + dt, 0.0)
        crashed = touched | (up < 0.0) | (self.dist > w["target_distance"] + LOST_MARGIN)
        reached = ~crashed & inside & (self.held >= w["hold_time"] - 1e-9)
        terminated = crashed | (reached & lands)
        late = self.time >= w["flight_time"] - 1e-9
        if self.endless:                        # only the first stage keeps its limit
            late = (late & self.limited()) | (self.power.charge <= 0.0)
        truncated = ~terminated & late
        spin = np.minimum(np.linalg.norm(self.spin, axis=1), MAX_SPIN)
        jerk = np.abs(action - self.prev_action).mean(axis=1) / 2.0
        seen = self._in_view(self.next)         # where it really is, wherever its dot is
        between = (np.abs(seen[:, 0]) <= self.lines) & (np.abs(seen[:, 1]) <= 1.0)     # and in the picture
        reward = (w["progress"] * (old_dist - self.dist)
                  + w["near"] * dt * np.exp(-(self.dist / NEAR_SCALE) ** 2)
                  + w["center"] * dt * between * ~self.grounded
                  + w["reached"] * reached
                  - w["crash"] * crashed
                  - w["floor"] * dt * self.grounded
                  - w["off_center"] * dt * ~between     # on the floor too, or staying there would avoid it
                  - w["tilt"] * dt * (1.0 - up)
                  - w["spin"] * dt * spin
                  - w["jerk"] * jerk)
        self.score += reward
        self.caught += dt * (between & ~self.grounded)
        self.targets += reached
        self.prev_action = action

        for i in np.flatnonzero(reached & ~lands):
            if STAGES[self.stage[i]].goal in ("points", "behind"):
                self._set_target(i, self.next[i].copy())
            else:                               # the same point again
                self._set_target(i, self.target[i].copy())
        obs = final_obs = self.observe()

        finished = []
        ended = np.flatnonzero(terminated | truncated)
        self.final_pictures = self.pictures.copy() if len(ended) else self.pictures
        for i in ended:
            finished.append({
                "targets": int(self.targets[i]), "crashed": bool(crashed[i]),
                "stage": int(self.stage[i]),
                "seconds": float(self.time[i]), "score": float(self.score[i]),
                "between": float(self.caught[i] / max(self.time[i], self.dt)),
                "distance": float(self.dist_sum[i] / self.steps[i])})
            self._start(i)
        if finished:
            self._first_pictures(ended)
            obs = self.observe()
        return obs, reward, terminated, truncated, final_obs, finished
