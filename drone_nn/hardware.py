"""How the real parts behave: motors, battery, distance sensors, camera, lights, position estimate.

The drone is a Crazyflie 2.1 with Bitcraze's thrust upgrade kit (7x20 mm motors, 51 mm
propellers). Where the figures come from:
  FW        Bitcraze's firmware (crazyflie-firmware, master), for this kit
  KIT       flight measurements of this kit (learnsyslab/drone-models, cf2x_T350)
  PWM       Bitcraze's "PWM to thrust" measurements, standard motors
  ST        the VL53L1X datasheet (DS12385)
  ST5       the VL53L5CX datasheet (DS13754, rev 2)
  HMS       the HM01B0 camera sensor's datasheet (Himax, V05, 2016)
  HMM       the datasheet of that sensor with its 87 degree lens (HM01B0-ANA-00FT870, 2021)
  DRV       the AI-deck's camera driver, himax.c (GreenWaves gap_sdk)
  NC        NanoCockpit, camera drivers and measurements on the AI-deck (arXiv 2601.07476)
  GPD       gym-pybullet-drones (identified by Forster, 2015)
  LED       the Cree XLamp XQ-E white LED's datasheet
  PMW       the PMW3901 motion sensor's datasheet (PixArt, v1.40)
  FLOW      a Crazyflie with Flow deck v2 against motion capture (arXiv 2501.03416)
  ESTIMATE  our own guess
"""

from __future__ import annotations

import math

import numpy as np

GRAVITY = 9.81

# ---- motors ----------------------------------------------------------------- #
THRUST_MAX = 0.18                       # N per motor (FW)
THRUST_MIN = 0.01922636758983749        # N, the firmware switches off below this (FW)
VOLTS_TO_THRUST = (0.0028358638322392503, 0.010263198062061085, 0.01011557616217668,
                   0.006728127583707208)                        # cubic, N (FW)
RPM_LINEAR, RPM_SQUARE = -7.167227176573658e-7, 2.9401303690194613e-10  # to N (KIT)
SPEED_UP = 11.374753209400291           # per second, times the rpm still to gain (KIT)
SLOW_DOWN = 0.00037867688499079635      # per second, times the rpm squared to lose (KIT)
PROP_INERTIA = 38.93e-9                 # kg m2, measured on the similar Brushless propeller
TURNS = np.array([1.0, -1.0, 1.0, -1.0])    # m1..m4: 1 = counterclockwise from above
MOTOR_SPREAD = 0.04                     # motors differ in strength by this (ESTIMATE)
LAG_SPREAD = 0.15                       # and in delay by this (ESTIMATE)

# Time from the drone moving to the motors being told: gyroscope filters (116 and 80 Hz,
# about 5 ms, FW), the network on its processor (2 ms: 1.0 ms for one half this size, arXiv
# 2512.14450) and the 1 kHz control loop. 8 ms in steps of the physics.
COMMAND_DELAY = 0.008

# ---- battery ---------------------------------------------------------------- #
BATTERY_AH = 0.25
GRAMS = (0.0, 1.6, 4.8, 7.9, 10.9, 13.9, 17.3, 21.0, 24.4, 28.6, 32.8, 37.3, 41.7, 46.0,
         51.9, 57.9, 75.0)                 # total thrust (PWM)
AMPS = (0.24, 0.37, 0.56, 0.75, 0.94, 1.15, 1.37, 1.59, 1.83, 2.11, 2.39, 2.71, 3.06,
        3.46, 3.88, 4.44, 6.04)         # current at that thrust (PWM; the last one
                                        # carries the line on to the kit's full thrust)
KIT_AMPS = 7.0 / 6.0                    # the kit hovers 6 minutes instead of 7 (Bitcraze)
SAG_OHMS = (4.01 - 3.30) / (4.44 - 0.24)                        # voltage drop (PWM)
CHARGE = np.linspace(0.0, 1.0, 11)
REST_VOLTS = (3.00, 3.78, 3.83, 3.87, 3.89, 3.92, 3.96, 4.00, 4.04, 4.10, 4.20)  # (FW)

# ---- air -------------------------------------------------------------------- #
DRAG = np.array([0.0152, 0.0152, 0.0220])   # N per m/s along the drone's x, y, z (KIT)
PROP_RADIUS = 0.0255                    # m, 51 mm propellers (Bitcraze)
GROUND_GAIN = 11.36859                  # extra lift close to a surface (GPD)
GROUND_NEAREST = 0.0378                 # m, the effect stops growing here (GPD)
GROUND_REACH = 0.3                      # m, above this it is under half a percent

# ---- downward laser (VL53L1x) on the Flow deck -------------------------------- #
RANGER_MAX = 2.9                        # m, medium distance mode, in the dark (ST)
RANGER_SECONDS = 0.025                  # between readings (FW)
RANGER_OFFSET = 0.02                    # m, fixed error (ST: +-20 mm)
RANGER_HALF_ANGLE = math.radians(13.5)  # the beam is a 27 degree cone (ST)

# ---- 3D sensors (VL53L5CX), one on every side --------------------------------- #
# Each gives a picture of 8 x 8 distances. How far a zone sees depends on how much infrared
# light comes back: a power of the surface's reflectance, fitted to the datasheet's white
# (88 %) and grey (13 % in infrared) targets.
DEPTHS = ("front", "back", "left", "right", "up", "down")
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
DEPTH_AMPS = 6 * 0.313 / 3.3            # all six measuring (ST5, table 13), through a plain
                                        # voltage regulator (ESTIMATE)

# ---- camera (Himax HM01B0 on the AI-deck) ------------------------------------- #
# 320 x 320 grey pixels. The network gets them shrunk to 80 x 80, every 4 x 4 averaged,
# which the AI-deck's own processor would do together with the image layers.
EYE_SIDE = 80                           # pixels each way for the network
# It runs with the settings the AI-deck's own camera driver loads, at a 6 MHz pixel clock: a line
# takes 376 ticks and a picture 534 lines (DRV).
EYE_LINE = 376 / 6e6                    # s, one row (DRV, NC)
EYE_SECONDS = 534 * EYE_LINE            # between pictures, 30 a second (DRV)
EYE_READ = 320 * EYE_LINE               # s from the top row to the bottom one
EYE_LIGHT = 340 * EYE_LINE              # s each row collects light at most, 21 ms (DRV); less when it is bright
EYE_DELAY = 0.0303                      # from taking it to the drone acting on it: measured on an AI-deck, with
                                        # a network about ten times the work of ours (NC, table 2)
EYE_HALF = 320 * 3.6e-6 / 2 / 0.66e-3   # half the view if the lens did not bend: 3.6 um pixels, 0.66 mm (HMS, HMM)
EYE_BEND = math.tan(math.radians(43.5)) / EYE_HALF - 1.0    # it does, so that the view is 87 degrees (HMM)
EYE_GREY = 0x3C / 255                   # how bright its own exposure makes a picture (DRV)
EYE_PACE = 1.0 - math.exp(-4.0 * EYE_SECONDS)       # how quickly it adjusts (ESTIMATE)
EYE_AMPLIFY = 8.0 * 3.0                 # at most: 8 times before it is turned into numbers, 3 times after (DRV)
# Noise, in electrons. At best the signal is 38.7 dB over its noise, which is then that of light
# itself: a full pixel holds the square of that. Its range is 64 dB, and 70 dB amplified 8 times:
# the noise without light, part of it from after the amplifier (all HMS).
EYE_FULL = 10 ** (38.7 / 10)
_PLAIN, _AMPLIFIED = (EYE_FULL / 10 ** (range_ / 20) for range_ in (64.0, 70.0))
EYE_AFTER = (_PLAIN ** 2 - _AMPLIFIED ** 2) / (1.0 - 1.0 / 8 ** 2)      # squared
EYE_BEFORE = _PLAIN ** 2 - EYE_AFTER                                    # squared
# How full a pixel gets per cd/m2 it looks at, collecting light for as long as it can: an f/2.4
# lens (HMM) that passes 90 % (ESTIMATE), 5.6 V per lux second (HMS), full at 0.8 V (ESTIMATE:
# neither is published). In less light it amplifies, noise and all.
EYE_FILL = math.pi * 0.9 / (4 * 2.4 ** 2) * EYE_LIGHT * 5.6 / 0.8

# ---- lights: two white LEDs, one ahead and one down ---------------------------- #
# Rooms count light in watts. 140 lumens each makes their bulbs 800 lm, their strip lights
# 3400 lm and a room on an overcast day 450 lux. By night through a window there is far less
# than they show (ESTIMATE): 0.05 lux by the moon, 1 lux by a street light.
LUMENS = 140.0
LUMENS_AT_NIGHT = {"moonlight": 1.5, "street-light": 30.0}
LAMPS = ("front", "down")
LAMP_LUMENS, LAMP_AMPS = 110.0, 0.35    # each, at 2.9 V (LED)
# Candela straight ahead, and how it falls off to the sides as a power of the cosine. The
# front one is bare: half as bright 60 degrees off (LED). The other has a Carclo 10414 lens, which
# passes 84.5 % and is half as bright 19.6 degrees off. Its makers and shops give 31.5 to 43 degrees
# across, for other LEDs, so on this one the angle is an ESTIMATE.
LAMP_FOCUS = np.array([1.0, math.log(0.5) / math.log(math.cos(math.radians(19.6)))])
LAMP_CANDELA = LAMP_LUMENS * np.array([1.0, 0.845]) * (LAMP_FOCUS + 1) / (2 * math.pi)
LAMP_EDGE = np.cos(np.radians([[70.0, 58.0], [50.0, 41.0]]))    # no light past the first, all of it within the second
LAMP_NEAREST = np.array([0.06, 0.02])   # m, nothing closer is lit: the hood, and the drone's own feet
LAMP_BELOW = 100.0                      # lux in the room: darker than this and they are on (ESTIMATE)
LAMP_AFTER = 0.2, 3.0                   # s it must stay darker before they go on, or 1.5 times brighter before
                                        # they go off, so lightning does not switch them off (ESTIMATE)
LAMP_VOLTS = 2.75, 3.05                 # of the battery: out, and from here on full (LED; driver ESTIMATE)
# How they fail (ESTIMATE): one or both, "out", a loose contact ("flicker") or a weak one ("dim").
LAMP_BOTH = 0.3                         # of failures take both
LAMP_FAULTS = ("out", "flicker", "dim")
LAMP_DIM = 0.05, 0.5                    # what is left of its light
LAMP_FLICKER = 0.4, 0.12                # s a loose contact holds, and is gone, on average

# ---- position estimate ------------------------------------------------------- #
# A real drone works out its speed from the Flow deck's downward camera and adds that up
# to get its position, so sideways it slowly loses track of where it is. The size and pace
# of the speed error follow from the firmware's filter: 0.2 pixels of error per picture
# (100 a second, 35 pixels over 0.71674) and 0.5 m/s2 of unexplained acceleration.
FLOW_ERROR = 0.2 * 0.71674 / (35 * 0.01)        # m/s per metre of height, one picture (FW)
FLOW_TRUST = 0.5 * 0.01                         # m/s of doubt added per picture (FW)
SCALE_ERROR = 0.06                      # share of the speed itself; brings the total to the
                                        # 0.075 m/s measured at up to 1 m/s (FLOW)
CLIMB_ERROR, CLIMB_SECONDS = 0.03, 0.06         # m/s up and down, from the filter (FW)
HEIGHT_ERROR, HEIGHT_SECONDS = 0.021, 5.0       # m (FLOW), wanders at this pace (ESTIMATE)
TILT_ERROR, TILT_SECONDS = 0.0283, 5.0          # rad, 1.62 degrees (FLOW), pace (ESTIMATE)
FLOW_LUX = 60.0                         # its camera needs this much light on the ground (PMW); with
                                        # less its error grows as the light fades (ESTIMATE), and
FLOW_BLIND = 2000.0                     # that many times worse it only feels itself speed up
SPIN_MOST = math.radians(2000)           # rad/s, where the gyroscope's range ends (FW)
SPIN_JITTER = 0.1                       # rad/s, gyroscope noise with the motors running, as
                                        # the firmware's filter assumes (FW)


def laser_cone():
    """(13, 3) directions in the drone's frame: straight down, 4 rays half way out and 8
    around the edge of the cone."""
    rays = [(0.0, 0.0, -1.0)]
    for angle, count in ((RANGER_HALF_ANGLE / 2, 4), (RANGER_HALF_ANGLE, 8)):
        for turn in np.arange(count) * 2 * math.pi / count:
            rays.append((math.sin(angle) * math.cos(turn), math.sin(angle) * math.sin(turn),
                         -math.cos(angle)))
    return np.array(rays)


def depth_rays():
    """(6, 64, 4, 3) directions in the drone's frame, 4 rays per zone. Zones go row by row
    from the top left, as seen looking out. The pictures up and down join on to the front
    one: ahead is at the bottom of the one up, and at the top of the one down."""
    x, y, z = np.eye(3)
    frames = ((x, y, z), (-x, -y, z), (y, -x, z), (-y, x, z), (z, y, -x), (-z, y, x))
    zone = DEPTH_VIEW / DEPTH_SIDE
    middle = DEPTH_VIEW / 2 - zone * (np.arange(DEPTH_SIDE) + 0.5)
    high, left = (a.ravel() for a in np.meshgrid(middle, middle, indexing="ij"))
    out = []
    for way, side, up in frames:
        for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            out.append(way + np.tan(left + b * zone / 4)[:, None] * side
                       + np.tan(high + a * zone / 4)[:, None] * up)
    out = np.array(out).reshape(6, 4, -1, 3).transpose(0, 2, 1, 3)
    return out / np.linalg.norm(out, axis=-1, keepdims=True)


def _depth_edge():
    """(64,) how far each zone sees compared with the middle ones."""
    off = np.abs(np.arange(DEPTH_SIDE) - (DEPTH_SIDE - 1) / 2) / ((DEPTH_SIDE - 1) / 2)
    return 1.0 - (1.0 - DEPTH_CORNER) * (off[:, None] ** 2 + off ** 2).ravel() / 2


DEPTH_EDGE = _depth_edge()


def depth_pictures(metres, shine, ways, light, rng):
    """What the 3D sensors report, (k, 64): 0 where they see nothing, up to 1 for touching.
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


def eye_gain(light, gain, lumens, pace=EYE_PACE):
    """The camera's next exposure, from the middle of its picture. ``light`` (k, side, side) in
    units of ``lumens`` (k,)"""
    edge = round(0.12 * EYE_SIDE)
    seen = np.minimum(light[:, edge:-edge, edge:-edge] * gain[:, None, None], 1.0).mean(axis=(1, 2))
    return np.clip(gain * (EYE_GREY / np.maximum(seen, 0.0005)) ** pace, 1e-4,
                   EYE_AMPLIFY * EYE_FILL * lumens)


def eye_time(gain, lumens):
    """How long each row collects light, s. It gets brighter by that first, then amplifies."""
    return EYE_LIGHT * min(1.0, gain / (EYE_FILL * lumens))


def eye_pictures(light, gain, lumens, stripes, rng):
    """(k, side, side) pictures of 0 to 255 from how bright each pixel is. ``stripes``
    (k, side) is what each column of this camera is off by."""
    value = np.minimum(light * gain[:, None, None], 1.0)
    more = np.maximum(gain / (EYE_FILL * lumens), 1.0)[:, None, None]   # how much it amplifies
    before = np.minimum(2.0 ** np.floor(np.log2(more)), 8.0)            # of that, before it is numbers: 1, 2, 4 or 8
    dark = EYE_BEFORE + EYE_AFTER / before ** 2
    # That of light, that without light, and rounding to 256 steps; 16 pixels averaged.
    spread = np.sqrt(value * more / EYE_FULL + dark * (more / EYE_FULL) ** 2 + 1 / (12 * 255 ** 2)) / 4
    value = value + spread * rng.standard_normal(value.shape, np.float32) + stripes[:, None, :] * more
    return np.round(255.0 * np.clip(value, 0.0, 1.0) ** (1 / 2.2)).astype(np.uint8)


def laser_noise(metres):
    """Standard deviation of one reading, as the firmware's own filter assumes (FW)."""
    return 0.0025 * (1.0 + math.exp(math.log(80.0) / 1.5 * (metres - 2.5)))


def rpm_for(newtons):
    """The propeller speed that gives this thrust, 0 for none."""
    return np.where(newtons > 0, (-RPM_LINEAR + np.sqrt(
        RPM_LINEAR ** 2 + 4 * RPM_SQUARE * np.maximum(newtons, 0.0))) / (2 * RPM_SQUARE), 0)


def thrust_at(rpm):
    return np.maximum(RPM_LINEAR * rpm + RPM_SQUARE * rpm ** 2, 0.0)


MAX_RPM = float(rpm_for(THRUST_MAX))


def follow(rpm, goal, h, pace=1.0):
    """Propeller speeds ``h`` seconds on. They gain speed slower than they lose it."""
    rate = np.where(goal >= rpm, SPEED_UP * (goal - rpm), SLOW_DOWN * (goal ** 2 - rpm ** 2))
    return rpm + rate * pace * h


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
        self.volts = np.full(n, 4.0)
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
        grams = 1000 / GRAVITY * thrust_at(self.rpm[which]).sum(axis=1)
        amps = KIT_AMPS * np.interp(grams, GRAMS, AMPS) + DEPTH_AMPS + self.lamp_amps[which]
        self.volts[which] = np.interp(self.charge[which], CHARGE, REST_VOLTS) \
            - SAG_OHMS * amps
        self.amps[which] = amps
        return amps

    def step(self, wanted, substeps: int):
        """Take the order ``wanted`` (newtons per motor) and run ``substeps``. Returns the
        thrust at each, (substeps, n, 4), and the twist on the drone from propellers
        changing speed, (substeps, n)."""
        wanted = np.where(wanted < THRUST_MIN, 0.0, wanted)
        # The firmware makes up for a draining battery until it runs out of voltage.
        most = np.maximum(np.polyval(VOLTS_TO_THRUST, self.volts), 0.0)[:, None]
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
        self.level = (self.on * np.clip((volts - out) / (full - out), 0.0, 1.0))[:, None] \
            * np.where(time[:, None] >= self.fails, left, 1.0)
        return self.level


class Estimate:
    """The error in where ``n`` drones think they are."""

    def __init__(self, n: int):
        self.pos, self.drift, self.tilt = (np.zeros((n, 3)) for _ in range(3))
        self.scale = np.zeros((n, 1))

    @staticmethod
    def _flow(height, worse=1.0):
        """Size and pace of the sideways speed error: worse and slower higher up, and in the dark."""
        seen = FLOW_ERROR * np.maximum(height, 0.1) * worse
        return np.sqrt(FLOW_TRUST * seen), 0.01 * seen / FLOW_TRUST

    def start(self, i: int, height: float, rng):
        self.pos[i] = (0.0, 0.0, HEIGHT_ERROR * rng.normal())
        self.drift[i, :2] = self._flow(height)[0] * rng.normal(size=2)
        self.drift[i, 2] = CLIMB_ERROR * rng.normal()
        self.tilt[i] = TILT_ERROR * rng.normal(size=3)
        self.scale[i] = SCALE_ERROR * rng.normal()

    def new_target(self, i: int):
        """Targets are given from where the drone is, so old drift no longer matters."""
        self.pos[i, :2] = 0.0

    def vel(self, true_vel):
        """The error in speed."""
        error = self.drift.copy()
        error[:, :2] += self.scale * true_vel[:, :2]
        return error

    def step(self, dt: float, height, true_vel, lux, rng):
        """``lux`` (n,): how much light there is on the ground below."""
        def wander(error, size, seconds):
            keep = np.exp(-dt / seconds)
            return error * keep + size * np.sqrt(1.0 - keep ** 2) \
                * rng.normal(size=error.shape)

        self.pos[:, :2] += self.vel(true_vel)[:, :2] * dt
        self.pos[:, 2] = wander(self.pos[:, 2], HEIGHT_ERROR, HEIGHT_SECONDS)
        size, seconds = self._flow(height[:, None], np.clip(FLOW_LUX / np.maximum(lux, 1e-6), 1.0, FLOW_BLIND)[:, None])
        self.drift[:, :2] = wander(self.drift[:, :2], size, seconds)
        self.drift[:, 2] = wander(self.drift[:, 2], CLIMB_ERROR, CLIMB_SECONDS)
        self.tilt = wander(self.tilt, TILT_ERROR, TILT_SECONDS)
