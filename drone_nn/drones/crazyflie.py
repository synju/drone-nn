"""A Crazyflie 2.1 with Bitcraze's thrust upgrade kit (7x20 mm motors, 51 mm propellers), 43 grams.

Where the figures come from:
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

NAME = "Crazyflie"
XML = "crazyflie.xml"                   # in drone_nn/
MODELS, BACKUPS = "flight", "backups"   # in models/

# ---- how much room it needs, m --------------------------------------------------- #
BODY = 0.08                             # from its middle to the tips of its propellers
MIN_HEIGHT = 0.3                        # lowest target
HOVER_HEIGHT = 0.5                      # the first stage
NEXT_NEAREST = 0.5                      # along the floor, from a target to the next: else it would be right above or below
START_CLEARANCE = 0.4                   # between a start in the air and the nearest obstacle
FLOOR_CLEARANCE = 0.3                   # between a place on the floor and the nearest thing
TOP_CLEARANCE = 0.3                     # between a hovering place and what is above it
TARGET_CLEARANCE = 0.25                 # between a target and the nearest obstacle
HEADROOM, LANDS_FROM = 0.8, 0.6         # least height to hover at above a start; lowest start of a landing
TOP = 0.05                              # its highest part above its middle, about

# ---- how it is shown ----------------------------------------------------------- #
PARTS = {"arms": "Arms", "holders": "Motor holders", "motors": "Motors", "propellers": "Propellers",
         "base": "Base", "battery": "Battery", "camera": "Camera", "sensors": "Sensors"}      # that can be given a colour
SEAT, LARGER = 0.0170, 1.0              # m above its middle: its top board, where a head sits; how much larger than it was made
BLADES = "propeller_plastic"            # the material of all its propellers in the XML file
FRAME, ARM = "body_frame_plastic", 0.0145       # that of its frame, which is an arm this far from the middle, m along both sides
SOFT = 0.35, 1.7                        # how soft its camera's picture is, in pixels: from, over
STRIPES = 0.0016                        # how much its columns differ
VIEW = "320 x 320, grey, 87 degrees wide"       # its camera, in words
_MADE_OF = {"propeller_plastic": "propellers", "white": "holders", "burnished_chrome": "motors", "polished_plastic": "battery",
            "medium_gloss_plastic": "base", "deck_board": "base", "body_frame_plastic": "base", "laser": "sensors"}

FAR = 1.2                               # m: from there on it can be drawn simpler,
CELL = 0.0011                           # with corners this close made one, m
DARK = ((0, 0, 0, 0.026), (0, 0, 0.004, 0.015), 0.045)         # balls that darken what is near: its middle, each motor (from there), and all of it in one
FRONT_LAMP = (0.0224, 0.0095, 0), (0.02242, 0.0095, 0), 0.00046             # its lights: where each begins to shine, what of it glows (the chip
DOWN_LAMP = (-0.0161, 0, -0.0121), (-0.0161, 0, -0.01207), 0.00465          # ahead, the face of the lens below) and half as wide that is, m

# ---- flown by hand, in Play ------------------------------------------------------ #
# Mass and inertia are those of its XML file: change them together.
MASS, INERTIA = 0.0435, (1.78e-5, 2.04e-5, 3.29e-5)     # kg, kg m2
BLADES_AT = 0.0168                      # m, how high its propellers are drawn
ARM_LENGTH = 0.0325                     # m from its middle to a motor, along both sides
TWIST = 0.00516                         # N m that a propeller twists it, for each N it lifts
COASTS = 400.0                          # rpm a second that rubbing takes when a motor is switched off
EAGER = 2.5                             # how much more it asks of a motor than is needed, for its delay
FULL_VOLTS = 0.0                        # here its battery does not make it weaker
ROUND = 8, 0.0235, 0.002                # balls around each propeller: how many, how far out, how large, m
KNOCKS = 0.0035 * 0.35                  # N s with which a blade strikes something on
STANDS_AT = 0.0127                      # m, its middle when it stands
FEET = 0.045, 0.045                     # m from its middle, ahead and sideways
TALL = 0.12                             # m, so high must be free around it where it starts
NEEDS = 0.3, 0.2, 0.13                  # m around it that should be free there, the best first
EDGE = 0.02, 0.02                       # m that it keeps from the end of the world, sideways and up
ZOOM, ZOOMS = 0.48, (0.115, 3.0)        # m, how far behind it one is, to begin with, and at least and at most
BESIDE = 0.05, 0.04                     # m sideways and up that must be free along the way to there
NEAREST, TIGHT = 0.09, 0.44             # m, never closer; with less room than this, right behind it
LOUD = 0.4                              # m, up to there it is as loud as can be
STREAM = 0.05, 0.24, 0.03, 0.07, 2.0, 0.02      # its air: how wide it begins, how far it stays strong, from where, how high it runs along the floor, how far it reaches, m; and for less lift than this there is none, N
TONES = 0, 0.16, 1, 0.1, 0.5, 0.07, 0.42, 0.05, 0.22, 0.04, 0.12, 0.03, 0.2, 0.02, 0.07, 0.02, 0.06, 0.01, 0.08     # how strong each multiple of one turn is: two blades pass twice, brushes spark six times
EYE_AT = 0.0262, 0, -0.004              # where its camera looks from, m


def _balls():
    """Its outside as small balls: x, y, z and how large, m. Those around the propellers are apart, see ROUND."""
    def four(x, y, z, r):
        return [(a * x, b * y, z, r) for a in (1, -1) for b in (1, -1)]
    return (four(0.034, 0.034, -0.0097, 0.0028) + four(0.0245, 0.0135, -0.004, 0.0035)
            + four(0.0085, 0.0115, -0.01, 0.0025) + four(0.0105, 0.0105, 0.0185, 0.0025)
            + [one for s in (-0.0035, 0.0035) for far in (0.0192, -0.0192) for one in ((far, s, 0.0195, 0.002), (s, far, 0.0195, 0.002))]       # the 3D sensors
            + [(0.0262, 0, -0.004, 0.0074)]     # the camera, as far as its picture begins: it never looks inside things
            + [(0.0165, 0.004, -0.0083, 0.0017), (0.0165, -0.004, -0.0083, 0.0017)])


BALLS = _balls()

# ---- what it feels ------------------------------------------------------------- #
FLOOR_SENSE = True                      # it knows its place by looking at the floor, see floor_sense.py

_GRAVITY = 9.81

# ---- motors ----------------------------------------------------------------- #
THRUST_MAX = 0.18                       # N per motor (FW)
THRUST_MIN = 0.01922636758983749        # N, the firmware switches off below this (FW)
VOLTS_TO_THRUST = (0.0028358638322392503, 0.010263198062061085, 0.01011557616217668,
                   0.006728127583707208)                        # cubic, N (FW)
RPM_LINEAR, RPM_SQUARE = -7.167227176573658e-7, 2.9401303690194613e-10  # to N (KIT)
SLOWS_BY_SQUARE = True                  # how they lose speed
SPEED_UP = 11.374753209400291           # per second, times the rpm still to gain (KIT)
SLOW_DOWN = 0.00037867688499079635      # per second, times the rpm squared to lose (KIT)
PROP_INERTIA = 38.93e-9                 # kg m2, measured on the similar Brushless propeller

# Time from the drone moving to the motors being told: gyroscope filters (116 and 80 Hz,
# about 5 ms, FW), the network on its processor (2 ms: 1.0 ms for one half this size, arXiv
# 2512.14450) and the 1 kHz control loop. 8 ms in steps of the physics.
COMMAND_DELAY = 0.008

# ---- battery ---------------------------------------------------------------- #
CELLS = 1
BATTERY_AH = 0.25
GRAMS = (0.0, 1.6, 4.8, 7.9, 10.9, 13.9, 17.3, 21.0, 24.4, 28.6, 32.8, 37.3, 41.7, 46.0,
         51.9, 57.9, 75.0)                 # total thrust (PWM)
AMPS = (0.24, 0.37, 0.56, 0.75, 0.94, 1.15, 1.37, 1.59, 1.83, 2.11, 2.39, 2.71, 3.06,
        3.46, 3.88, 4.44, 6.04)         # current at that thrust (PWM; the last one
                                        # carries the line on to the kit's full thrust)
AMPS_TOGETHER = True                    # AMPS is for all four motors
KIT_AMPS = 7.0 / 6.0                    # the kit hovers 6 minutes instead of 7 (Bitcraze)
SAG_OHMS = (4.01 - 3.30) / (4.44 - 0.24)                        # voltage drop (PWM)
REST_VOLTS = (3.00, 3.78, 3.83, 3.87, 3.89, 3.92, 3.96, 4.00, 4.04, 4.10, 4.20)  # (FW)

# ---- air -------------------------------------------------------------------- #
DRAG = np.array([0.0152, 0.0152, 0.0220])   # N per m/s along the drone's x, y, z (KIT)
PROP_RADIUS = 0.0255                    # m, 51 mm propellers (Bitcraze)
ROTOR_HEIGHT = 0.013                    # m, their middle from the drone's own
GROUND_NEAREST = 0.0378                 # m, the effect stops growing here (GPD)
GROUND_REACH = 0.3                      # m, above this it is under half a percent

# ---- downward laser (VL53L1x) on the Flow deck -------------------------------- #
RANGER_MAX = 2.9                        # m, medium distance mode, in the dark (ST)
RANGER_SECONDS = 0.025                  # between readings (FW)
RANGER_OFFSET = 0.02                    # m, fixed error (ST: +-20 mm)
RANGER_HALF_ANGLE = math.radians(13.5)  # the beam is a 27 degree cone (ST)

# ---- 3D sensors (VL53L5CX), one on every side --------------------------------- #
# See hardware.py for how they behave.
SCANS = ()                              # it has no scanner,
MAP_CELL, SCANNER = 0.0, (0.0,) * 14    # so it makes no 3D map
_SIDE, _VIEW = 8, math.radians(45.0)    # zones each way, and how much they see
DEPTHS = ("front", "back", "left", "right", "up", "down")
BOARD_WATTS = 0.0
BOARD_AMPS = 6 * 0.313 / 3.3            # all six measuring (ST5, table 13), through a plain
                                        # voltage regulator (ESTIMATE)

# ---- camera (Himax HM01B0 on the AI-deck) ------------------------------------- #
# 320 x 320 grey pixels. The network gets them shrunk to 80 x 80, every 4 x 4 averaged,
# which the AI-deck's own processor would do together with the image layers.
# It runs with the settings the AI-deck's own camera driver loads, at a 6 MHz pixel clock: a line
# takes 376 ticks and a picture 534 lines (DRV).
EYE_LINE = 376 / 6e6                    # s, one row (DRV, NC)
EYE_SECONDS = 534 * EYE_LINE            # between pictures, 30 a second (DRV)
EYE_READ = 320 * EYE_LINE               # s from the top row to the bottom one
EYE_LIGHT = 340 * EYE_LINE              # s each row collects light at most, 21 ms (DRV); less when it is bright
EYE_DELAY = 0.0303                      # from taking it to the drone acting on it: measured on an AI-deck, with
                                        # a network about ten times the work of ours (NC, table 2)
EYE_SHAPE, EYE_COLOUR = 1.0, False      # square and grey (HMS)
EYE_HALF = 320 * 3.6e-6 / 2 / 0.66e-3   # half the view if the lens did not bend: 3.6 um pixels, 0.66 mm (HMS, HMM)
EYE_BEND = math.tan(math.radians(43.5)) / EYE_HALF - 1.0    # it does, so that the view is 87 degrees (HMM)
EYE_GREY = 0x3C / 255                   # how bright its own exposure makes a picture (DRV)
EYE_PACE = 1.0 - math.exp(-4.0 * EYE_SECONDS)       # how quickly it adjusts (ESTIMATE)
EYE_AMPLIFY = 8.0 * 3.0                 # at most: 8 times before it is turned into numbers, 3 times after (DRV)
# Noise, in electrons. At best the signal is 38.7 dB over its noise, which is then that of light
# itself: a full pixel holds the square of that. Its range is 64 dB, and 70 dB amplified 8 times:
# the noise without light, part of it from after the amplifier (all HMS).
EYE_PIXELS = 320                        # each way, before they are averaged into the network's
EYE_FULL = 10 ** (38.7 / 10)
_PLAIN, _AMPLIFIED = (EYE_FULL / 10 ** (range_ / 20) for range_ in (64.0, 70.0))
EYE_AFTER = (_PLAIN ** 2 - _AMPLIFIED ** 2) / (1.0 - 1.0 / 8 ** 2)      # squared
EYE_BEFORE = _PLAIN ** 2 - EYE_AFTER                                    # squared
# How full a pixel gets per cd/m2 it looks at, collecting light for as long as it can: an f/2.4
# lens (HMM) that passes 90 % (ESTIMATE), 5.6 V per lux second (HMS), full at 0.8 V (ESTIMATE:
# neither is published). In less light it amplifies, noise and all.
EYE_FILL = math.pi * 0.9 / (4 * 2.4 ** 2) * EYE_LIGHT * 5.6 / 0.8

# ---- lights: two white LEDs, one ahead and one down, see hardware.py ------------ #
LAMP_AMPS = 0.35                        # each, at 2.9 V (LED)
LAMP_VOLTS = 2.75, 3.05                 # of the battery: out, and from here on full (LED; driver ESTIMATE)

# ---- position estimate ------------------------------------------------------- #
# A real drone works out its speed from the Flow deck's downward camera and adds that up
# to get its position, so sideways it slowly loses track of where it is. This one also feels it
# with its 3D sensors, see sideways.py. The size and pace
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
SPIN_JITTER = 0.1                       # rad/s, gyroscope noise with the motors running, as
                                        # the firmware's filter assumes (FW)


# ---- its Blender model, see ../../blender/look_of.py ------------------------------- #
LOOK_PRINTED = ("pcb_frame", "pcb_back", "pcb_holder", "pcb_depth", "pcb_ai", "pcb_flow", "pcb_under", "pcb_lamp", "pcb_spot")     # with a colour of your own, what is printed on these stays
_LOOKS = {"clear": "holders", "nickel": "motors", "smoke": "propellers", "foil": "battery", "housing": "camera", "sensor": "sensors", "window": "sensors"}


def look_part(material, place):
    """Which part something of this material there belongs to, or None. Its frame is a board: its arms reach out."""
    if material in LOOK_PRINTED:
        return "arms" if min(abs(place[0]), abs(place[1])) > ARM else "base"
    return _LOOKS.get(material)


def look_turns(material, away):
    """Whether it turns with a propeller, ``away`` m from the motor's axis: as its "middle", its "blades" or not (None)."""
    return {"hub": "middle", "smoke": "blades"}.get(material)


def part_of(material, place):
    """Which part something in its XML file belongs to, or None."""
    if material == "burnished_chrome" and abs(place[1]) < 0.001 and place[0] < -0.015:
        return None                     # the USB socket on a board
    if material == "chip" and place[0] > 0.018:
        return "camera"
    return _MADE_OF.get(material)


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
    zone = _VIEW / _SIDE
    middle = _VIEW / 2 - zone * (np.arange(_SIDE) + 0.5)
    high, left = (a.ravel() for a in np.meshgrid(middle, middle, indexing="ij"))
    out = []
    for way, side, up in frames:
        for a, b in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            out.append(way + np.tan(left + b * zone / 4)[:, None] * side
                       + np.tan(high + a * zone / 4)[:, None] * up)
    out = np.array(out).reshape(6, 4, -1, 3).transpose(0, 2, 1, 3)
    return out / np.linalg.norm(out, axis=-1, keepdims=True)


def laser_noise(metres):
    """Standard deviation of one reading, as the firmware's own filter assumes (FW)."""
    return 0.0025 * (1.0 + math.exp(math.log(80.0) / 1.5 * (metres - 2.5)))


def amps_for(newtons):
    """What the motors take out of the battery to give this much each, (..., 4) to (...)."""
    return KIT_AMPS * np.interp(1000.0 / _GRAVITY * newtons.sum(axis=-1), GRAMS, AMPS)


def board_amps(volts):
    """What all but the motors and lights takes, beside what is in AMPS already."""
    return BOARD_AMPS


def thrust_left(volts):
    """(n,) newtons one motor can still give at this voltage."""
    return np.maximum(np.polyval(VOLTS_TO_THRUST, volts), 0.0)


def follow(rpm, goal, h, pace=1.0):
    """Propeller speeds ``h`` seconds on. They gain speed slower than they lose it."""
    rate = np.where(goal >= rpm, SPEED_UP * (goal - rpm), SLOW_DOWN * (goal ** 2 - rpm ** 2))
    return rpm + rate * pace * h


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
        size = self._flow(height)[0]
        self.drift[i, :2] = size * rng.normal(size=2)
        self.drift[i, 2] = CLIMB_ERROR * rng.normal()
        self.tilt[i] = TILT_ERROR * rng.normal(size=3)
        self.scale[i] = SCALE_ERROR * rng.normal()
        return size

    def new_target(self, i: int):
        """Targets are given from where the drone is, so old drift no longer matters. Returns what that was."""
        old = self.pos[i, :2].copy()
        self.pos[i, :2] = 0.0
        return old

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
        size, seconds = self.flow = self._flow(height[:, None], np.clip(FLOW_LUX / np.maximum(lux, 1e-6), 1.0, FLOW_BLIND)[:, None])
        self.drift[:, :2] = wander(self.drift[:, :2], size, seconds)
        self.drift[:, 2] = wander(self.drift[:, 2], CLIMB_ERROR, CLIMB_SECONDS)
        self.tilt = wander(self.tilt, TILT_ERROR, TILT_SECONDS)
