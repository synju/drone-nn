"""How the real parts of the drones behave: motors, battery, distance sensors, camera, lights.

Here is what all drones share. The figures of each, and what only it has, are in drones/: those of the chosen one can be
used as if they stood here (hw.THRUST_MAX), see take(). Where the figures come from:
  ST5       the VL53L5CX datasheet (DS13754, rev 2)
  GPD       gym-pybullet-drones (identified by Forster, 2015)
  LED       the Cree XLamp XQ-E white LED's datasheet
  ESTIMATE  our own guess
"""

from __future__ import annotations

import math
from types import ModuleType

import numpy as np

GRAVITY = 9.81

# ---- motors ----------------------------------------------------------------- #
TURNS = np.array([1.0, -1.0, 1.0, -1.0])    # m1..m4: 1 = counterclockwise from above
MOTOR_SPREAD = 0.04                     # motors differ in strength by this (ESTIMATE)
LAG_SPREAD = 0.15                       # and in delay by this (ESTIMATE)
CHARGE = np.linspace(0.0, 1.0, 11)      # of the battery, where REST_VOLTS says how much voltage it has
GROUND_GAIN = 11.36859                  # extra lift close to a surface (GPD, of a small drone)

# ---- distance sensors (VL53L5CX) --------------------------------------------- #
# Each gives a picture of 8 x 8 distances. How far a zone sees depends on how much infrared light comes back: a power
# of the surface's reflectance, fitted to the datasheet's white (88 %) and grey (13 % in infrared) targets.
DEPTH_SIDE = 8                          # zones each way
DEPTH_VIEW = math.radians(45.0)         # each way (ST5, table 2)
DEPTH_SECONDS = 1 / 15                  # between pictures, the fastest at 8 x 8 (ST5)
DEPTH_MAX = 4.0                         # m (ST5)
DEPTH_NEAREST = 0.02                    # m, nothing closer is measured (ST5)
DEPTH_WHITE = (3.5, 1.1)                # m, white target, in the dark and at 5 klux (ST5)
DEPTH_GREY = (1.3, 0.8)                 # m, grey target (ST5)
DEPTH_CORNER = 3.1 / 3.5                # the corner zones see less far (ST5)
DEPTH_ERROR = (0.05 / 2.7, 0.095 / 2.7)         # share of the distance, dark and 5 klux (ST5)
DEPTH_ERROR_NEAR = 0.015 / 2.7          # m, below 0.2 m (ST5)
DEPTH_FADE = 0.1                        # how gradually a zone loses sight (ESTIMATE)
DEPTH_SHINE = (0.1, 0.9)                # infrared reflectance of things in a room (ESTIMATE)

# ---- camera ------------------------------------------------------------------ #
EYE_SIDE = 80                           # pixels from top to bottom for the network; EYE_WIDE from left to right, see take()
EYE_GREYS = np.array((0.299, 0.587, 0.114), np.float32)     # how much of each colour is in a grey one
EYE_SHARE = np.array((0.25, 0.5, 0.25), np.float32)         # of a colour camera's pixels that see red, green and blue
EYE_DOT = 1.0625 * 2 / EYE_SIDE         # half as wide as the red dot drawn on it, 1 = half its height

# ---- lights: two white LEDs, one ahead and one down ---------------------------- #
# Rooms count light in watts. 140 lumens each makes their bulbs 800 lm, their strip lights
# 3400 lm and a room on an overcast day 450 lux. By night through a window there is far less
# than they show (ESTIMATE): 0.05 lux by the moon, 1 lux by a street light.
LUMENS = 140.0
LUMENS_AT_NIGHT = {"moonlight": 1.5, "street-light": 30.0}
LAMPS = ("front", "down")
LAMP_LUMENS = 110.0                     # each, with 0.35 A at 2.9 V (LED)
# Candela straight ahead, and how it falls off to the sides as a power of the cosine. The
# front one is bare: half as bright 60 degrees off (LED). The other has a Carclo 10414 lens, which
# passes 84.5 % and is half as bright 19.6 degrees off. Its makers and shops give 31.5 to 43 degrees
# across, for other LEDs, so on this one the angle is an ESTIMATE.
LAMP_FOCUS = np.array([1.0, math.log(0.5) / math.log(math.cos(math.radians(19.6)))])
LAMP_CANDELA = LAMP_LUMENS * np.array([1.0, 0.845]) * (LAMP_FOCUS + 1) / (2 * math.pi)
LAMP_EDGE = np.cos(np.radians([[70.0, 58.0], [50.0, 41.0]]))    # no light past the first, all of it within the second
LAMP_NEAREST = np.array([0.06, 0.02])   # m, nothing closer is lit: the drone itself
LAMP_BELOW = 100.0                      # lux in the room: darker than this and they are on (ESTIMATE)
LAMP_AFTER = 0.2, 3.0                   # s it must stay darker before they go on, or 1.5 times brighter before
                                        # they go off, so lightning does not switch them off (ESTIMATE)
# How they fail (ESTIMATE): one or both, "out", a loose contact ("flicker") or a weak one ("dim").
LAMP_BOTH = 0.3                         # of failures take both
LAMP_FAULTS = ("out", "flicker", "dim")
LAMP_DIM = 0.05, 0.5                    # what is left of its light
LAMP_FLICKER = 0.4, 0.12                # s a loose contact holds, and is gone, on average

SPIN_MOST = math.radians(2000)          # rad/s, where the gyroscope's range ends, of both drones


def _depth_edge():
    """(64,) how far each zone sees compared with the middle ones."""
    off = np.abs(np.arange(DEPTH_SIDE) - (DEPTH_SIDE - 1) / 2) / ((DEPTH_SIDE - 1) / 2)
    return 1.0 - (1.0 - DEPTH_CORNER) * (off[:, None] ** 2 + off ** 2).ravel() / 2


DEPTH_EDGE = _depth_edge()


def depth_pictures(metres, shine, ways, light, rng):
    """What the sensors below report, (k, 64): 0 where they see nothing, up to 1 for touching.
    ``metres`` (k, 64, 4) is how far each ray gets, ``shine`` how much infrared its surface
    reflects, ``ways`` (k, 64, 4, 3) where it goes; ``light`` (k,) is 0 in the dark, 1 at 5 klux."""
    light = np.asarray(light, float)[:, None]
    hit = metres < DEPTH_MAX
    nearest = metres.argmin(axis=2)[..., None]
    far = np.take_along_axis(metres, nearest, 2)[..., 0]
    # A surface seen at a slant sends less light back.
    spots = metres[..., None] * ways
    face = np.cross(spots[:, :, 1] - spots[:, :, 0], spots[:, :, 2] - spots[:, :, 0])
    slant = np.abs((face * ways[:, :, 0]).sum(-1)) / (np.linalg.norm(face, axis=-1) + 1e-12)
    slant = np.where(hit.all(axis=2), np.maximum(slant, 0.05), 0.5)
    back = np.take_along_axis(shine, nearest, 2)[..., 0] * slant * hit.mean(axis=2)

    def between(dark, bright):
        return dark * (bright / dark) ** light

    white, grey = between(*DEPTH_WHITE), between(*DEPTH_GREY)
    power = np.log(white / grey) / math.log(0.88 / 0.13)
    reach = white * DEPTH_EDGE * (np.maximum(back, 1e-6) / 0.88) ** power \
        * (1.0 + DEPTH_FADE * rng.normal(size=far.shape))
    error = np.where(far < 0.2, DEPTH_ERROR_NEAR, between(*DEPTH_ERROR) * far)
    read = np.maximum(far + error * rng.normal(size=far.shape), DEPTH_NEAREST)
    seen = hit.any(axis=2) & (far < reach)
    return np.where(seen, np.clip(1.0 - read / DEPTH_MAX, 0.0, 1.0), 0.0)


def eye_gain(light, gain, lumens, pace=None):
    """The camera's next exposure, from the middle of its picture. ``light`` (k, side, wide, 3) in
    units of ``lumens`` (k,)"""
    pace = EYE_PACE if pace is None else pace
    edge, end = round(0.12 * EYE_SIDE), round(0.12 * EYE_WIDE)
    seen = np.minimum(light[:, edge:-edge, end:-end] @ EYE_GREYS * gain[:, None, None], 1.0).mean(axis=(1, 2))
    return np.clip(gain * (EYE_GREY / np.maximum(seen, 0.0005)) ** pace, 1e-4,
                   EYE_AMPLIFY * EYE_FILL * lumens)


def eye_time(gain, lumens):
    """How long each row collects light, s. It gets brighter by that first, then amplifies."""
    return EYE_LIGHT * min(1.0, gain / (EYE_FILL * lumens))


def eye_pictures(light, gain, lumens, stripes, rng):
    """(k, side, wide, 3) pictures of 0 to 255, red first, or (k, side, wide, 1) of a grey camera, from how bright each pixel
    is (k, side, wide, 3). ``stripes`` (k, wide) is what each column of this camera is off by."""
    if not EYE_COLOUR:
        light = (light @ EYE_GREYS)[..., None]
    value = np.minimum(light * gain[:, None, None, None], 1.0)
    more = np.maximum(gain / (EYE_FILL * lumens), 1.0)[:, None, None, None]     # how much it amplifies
    before = np.minimum(2.0 ** np.floor(np.log2(more)), 8.0)            # of that, before it is numbers: 1, 2, 4 or 8
    dark = EYE_BEFORE + EYE_AFTER / before ** 2
    # That of light, that without light, and rounding to 256 steps; many pixels averaged.
    spread = np.sqrt(value * more / EYE_FULL + dark * (more / EYE_FULL) ** 2 + 1 / (12 * 255 ** 2)) / (EYE_PIXELS / EYE_SIDE)
    if EYE_COLOUR:                          # only so many of them see each colour
        spread = spread / np.sqrt(EYE_SHARE)
    value = value + spread * rng.standard_normal(value.shape, np.float32) + stripes[:, None, :, None] * more
    return np.round(255.0 * np.clip(value, 0.0, 1.0) ** (1 / 2.2)).astype(np.uint8)


def eye_spot(way):
    """Where a camera sees something: (k, 2) to the right and up from the middle of its picture, 1 = half its height, so its
    sides are at EYE_SHAPE; nan for what is behind it. ``way`` (k, 3): how far that is to the right, up and back."""
    way = np.asarray(way, float)
    ahead = np.where(way[:, 2] < -0.02, -way[:, 2], np.nan)[:, None]
    flat = way[:, :2] / ahead / EYE_HALF
    far, k = np.hypot(*flat.T)[:, None], math.sqrt(3 * EYE_BEND)
    bent = 2 / k * np.sinh(np.arcsinh(1.5 * k * far) / 3)       # the lens bends it inwards: far = bent + EYE_BEND bent^3
    return flat * np.where(far > 1e-9, bent / np.maximum(far, 1e-9), 1.0)


def eye_lines(degrees):
    """How far from the middle of the picture, as in eye_spot, the two upright lines are that many degrees to each side."""
    return float(eye_spot([[math.tan(math.radians(degrees)), 0.0, -1.0]])[0, 0])


def eye_marked(pictures, spots, lines, far=None):
    """What the network gets, (k, EYE_LAYERS, side, wide): the picture (its three colours, or the grey one) and, apart from it,
    what is drawn on top, so that it can never be mistaken for something in the room. Two red lines at ``lines`` from the
    middle, half as strong there as the red dot at ``spots`` (k, 2), see eye_spot. A drone that makes a 3D map gets as the last one
    ``far`` (k, side, wide): how close the map says that everything in the picture is, see mapped.py."""
    pixel = 2 / EYE_SIDE
    across, up = ((np.arange(many) + 0.5) * pixel - many / EYE_SIDE for many in (EYE_WIDE, EYE_SIDE))      # of each pixel
    line = np.clip(1.0 - np.abs(np.abs(across) - lines) / pixel, 0.0, 1.0)[None, None, :]
    away = np.hypot(across[None, None, :] - spots[:, 0, None, None], up[None, ::-1, None] - spots[:, 1, None, None])
    dot = np.nan_to_num(np.clip((EYE_DOT - away) / pixel + 0.5, 0.0, 1.0))
    red = 255.0 * np.array((1.0, 0.0, 0.0) if EYE_COLOUR else EYE_GREYS[:1])       # in grey: as bright as red is
    shown = pictures + np.maximum(line, dot)[..., None] * (red - pictures)
    drawn = np.maximum(255.0 * dot, 127.0 * line * (1.0 - dot))
    layers = [*np.moveaxis(shown, -1, 0), drawn, *([] if far is None else [far])]
    return np.round(np.stack(layers, 1)).astype(np.uint8)


def rpm_for(newtons):
    """The propeller speed that gives this thrust, 0 for none."""
    return np.where(newtons > 0, (-RPM_LINEAR + np.sqrt(
        RPM_LINEAR ** 2 + 4 * RPM_SQUARE * np.maximum(newtons, 0.0))) / (2 * RPM_SQUARE), 0)


def thrust_at(rpm):
    return np.maximum(RPM_LINEAR * rpm + RPM_SQUARE * rpm ** 2, 0.0)


class Power:
    """The motors and battery of ``n`` drones, in steps of ``h`` seconds."""

    def __init__(self, n: int, h: float):
        self.h = h
        self.rpm = np.zeros((n, 4))
        self.guess = np.zeros((n, 4))       # rpm the drone itself can work out
        self.strength = np.ones((n, 4))
        self.pace = np.ones((n, 1))
        self.alive = np.ones((n, 4))        # 0 = this motor does nothing
        self.charge = np.ones(n)
        self.amps = np.ones(n)              # drawn now
        self.volts = np.full(n, 4.0 * CELLS)
        self.lamp_amps = np.zeros(n)        # what the lights take
        # Orders on their way to the motors, one per step of the delay.
        self.queue = np.zeros((max(1, round(COMMAND_DELAY / h)), n, 4))
        self.slot = 0

    def start(self, i: int, hover: float, rng):
        """A new flight: slightly different motors, any charge from nearly empty to full,
        motors already giving ``hover`` newtons each (0: standing still)."""
        self.alive[i] = 1.0
        self.strength[i] = 1.0 + rng.uniform(-MOTOR_SPREAD, MOTOR_SPREAD, 4)
        self.pace[i] = 1.0 / (1.0 + rng.uniform(-LAG_SPREAD, LAG_SPREAD))
        self.rpm[i] = self.guess[i] = rpm_for(hover)
        self.queue[:, i] = hover
        self.charge[i] = rng.uniform(0.15, 1.0)
        self._battery(slice(i, i + 1))

    def fail(self, i: int, motor: int, loss: float):
        """A motor loses this part of its thrust. The drone is not told."""
        if loss >= 1.0:
            self.alive[i, motor] = 0.0
        else:
            self.strength[i, motor] *= 1.0 - loss

    def _battery(self, which):
        """Current drawn and the voltage left under that load."""
        resting = np.interp(self.charge[which], CHARGE, REST_VOLTS)
        amps = amps_for(thrust_at(self.rpm[which])) + board_amps(resting) + self.lamp_amps[which]
        self.volts[which] = resting - SAG_OHMS * amps
        self.amps[which] = amps
        return amps

    def step(self, wanted, substeps: int):
        """Take the order ``wanted`` (newtons per motor) and run ``substeps``. Returns the
        thrust at each, (substeps, n, 4), and the twist on the drone from propellers
        changing speed, (substeps, n)."""
        wanted = np.where(wanted < THRUST_MIN, 0.0, wanted)
        # Its controller makes up for a draining battery until it runs out of voltage.
        most = thrust_left(self.volts)[:, None]
        thrust = np.empty((substeps, *self.rpm.shape))
        twist = np.empty((substeps, len(self.rpm)))
        for s in range(substeps):
            order = self.queue[self.slot].copy()
            self.queue[self.slot] = wanted
            self.slot = (self.slot + 1) % len(self.queue)
            before = self.rpm
            self.rpm = follow(before, rpm_for(np.minimum(order, most)) * self.alive, self.h, self.pace)
            self.guess = follow(self.guess, rpm_for(order), self.h)
            thrust[s] = self.strength * thrust_at(self.rpm)
            twist[s] = -PROP_INERTIA * 2 * math.pi / 60 / self.h \
                * ((self.rpm - before) @ TURNS)
        amps = self._battery(slice(None))
        self.charge = np.maximum(
            self.charge - amps * substeps * self.h / 3600.0 / BATTERY_AH, 0.0)
        return thrust, twist

    def seconds_left(self, amps):
        """(n,) until the batteries are empty when this much is drawn."""
        return self.charge * 3600.0 * BATTERY_AH / amps

    def momentum(self):
        """(n,) spin the propellers carry together, about the drone's up axis."""
        return PROP_INERTIA * 2 * math.pi / 60 * (self.rpm @ TURNS)


class Lamps:
    """The two lights of ``n`` drones, ahead and down. They come on by themselves in the dark."""

    def __init__(self, n: int):
        self.on = np.zeros(n, dtype=bool)
        self.wanted = None, None                # for watching: each always on (True), always off (False) or by itself
        self.lit = np.zeros((n, 2), dtype=bool)     # which are switched on
        self.waited = np.zeros(n)               # s it has been too bright or too dark for how they are
        self.fails = np.full((n, 2), np.inf)    # flight time when it does
        self.fault = np.zeros((n, 2), dtype=int)    # how, of LAMP_FAULTS
        self.left = np.ones((n, 2))             # of its light, when dim
        self.touching = np.ones((n, 2), dtype=bool)     # a loose contact
        self.level = np.zeros((n, 2))           # how bright now, 1 = all it has

    def start(self, i: int, lux: float, chance: float, seconds: float, rng):
        """A new flight, in a room this bright. ``chance``: that a light fails, right from the
        start or within so many ``seconds``. The drone is not told."""
        self.on[i], self.waited[i] = lux < LAMP_BELOW, 0.0
        self.fails[i], self.touching[i] = np.inf, True
        if rng.uniform() < chance:
            which = slice(None) if rng.uniform() < LAMP_BOTH else int(rng.integers(2))
            self.fails[i, which] = (rng.uniform() < 0.5) * rng.uniform(0.0, seconds)
            self.fault[i] = rng.integers(len(LAMP_FAULTS))
            self.left[i] = rng.uniform(*LAMP_DIM)

    def step(self, dt: float, time, volts, lux, rng):
        """How bright each is now, (n, 2). ``lux``: the light in its room."""
        other = np.where(self.on, lux > 1.5 * LAMP_BELOW, lux < LAMP_BELOW)
        self.waited = np.where(other, self.waited + dt, 0.0)
        change = other & (self.waited >= np.where(self.on, LAMP_AFTER[1], LAMP_AFTER[0]))
        self.on ^= change
        self.waited[change] = 0.0
        swap = rng.uniform(size=self.level.shape) < dt / np.where(self.touching, *LAMP_FLICKER)
        self.touching ^= swap
        left = np.choose(self.fault, (0.0, self.touching, self.left))
        out, full = LAMP_VOLTS
        works = np.where(time[:, None] >= self.fails, left, 1.0)
        self.lit = np.repeat(self.on[:, None], 2, axis=1)
        for k, wanted in enumerate(self.wanted):
            if wanted is not None:
                self.lit[:, k], works[:, k] = wanted, 1.0
        self.level = self.lit * np.clip((volts - out) / (full - out), 0.0, 1.0)[:, None] * works
        return self.level


def take(drone: ModuleType):
    """From now on the figures here are those of this drone (one of drones/)."""
    ours = globals()
    for name in _taken:
        ours.pop(name, None)
    _taken[:] = [name for name, value in vars(drone).items() if not name.startswith("_") and not isinstance(value, ModuleType) and name != "annotations"]
    ours.update({name: vars(drone)[name] for name in _taken})
    ours["MAX_RPM"] = float(rpm_for(drone.THRUST_MAX))
    ours["EYE_WIDE"] = round(EYE_SIDE * drone.EYE_SHAPE)
    ours["EYE_LAYERS"] = (3 if drone.EYE_COLOUR else 1) + 1 + bool(drone.MAP_CELL)      # of what the network gets, see eye_marked


_taken: list[str] = []
from . import drones            # noqa: E402 - it needs all of the above

take(drones.now())
