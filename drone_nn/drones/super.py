"""The SUPER frame with the sensors and computer of FAST-LIVO2, 7 inch propellers, 1.7 kg. Every part is in ../../drone.md.

Where the figures come from:
  TM        T-Motor's own measurements of the F90 KV1300 with this HQ 7x4x3 propeller
  MID       the Livox Mid-360's specifications and user manual (2024)
  ST5       the VL53L5CX datasheet (DS13754, rev 2)
  HIK       the camera's and the lens's datasheets (Hikrobot MV-CA013-21UC, MVL-HF0628M-6MPE)
  CAL       the calibration of that camera with that lens (LIV_handhold)
  LIVO      FAST-LIVO2's own tests (arXiv 2408.14035)
  GPD       gym-pybullet-drones (identified by Forster, 2015)
  BMI       the BMI088 motion sensor's datasheet
  COUNTED   worked out from the figures above and the sizes in drone.md
  ESTIMATE  our own guess
"""

from __future__ import annotations

import math

import numpy as np

NAME = "SUPER, FAST-LIVO2"
XML = "drone.xml"                       # in drone_nn/
MODELS, BACKUPS = "drone", "drone_backups"      # in models/

# ---- how much room it needs, m --------------------------------------------------- #
BODY = 0.24                             # from its middle to the tips of its propellers
MIN_HEIGHT = 0.45                       # lowest target
HOVER_HEIGHT = 0.8                      # the first stage
NEXT_NEAREST = 0.7                      # along the floor, from a target to the next: else it would be right above or below
START_CLEARANCE = 0.5                   # between a start in the air and the nearest obstacle
FLOOR_CLEARANCE = 0.42                  # between a place on the floor and the nearest thing
TOP_CLEARANCE = 0.4                     # between a hovering place and what is above it
TARGET_CLEARANCE = 0.38                 # between a target and the nearest obstacle
HEADROOM, LANDS_FROM = 1.0, 0.7         # least height to hover at above a start; lowest start of a landing
TOP = 0.12                              # its highest part above its middle, about

# ---- how it is shown ----------------------------------------------------------- #
PARTS = {"arms": "Arms", "legs": "Legs", "motors": "Motors", "propellers": "Propellers",
         "base": "Base", "battery": "Battery", "camera": "Camera", "scanner": "Scanner"}      # that can be given a colour
SEAT, LARGER = 0.1060, 2.2              # m above its middle: the top of its scanner, where a head sits; how much larger than it was made
BLADES = "propellers"                   # the material of all its propellers in the XML file
FRAME, ARM = None, 0.0                  # that of its frame, if its arms are no part of their own
SOFT = 0.05, 1.1                        # how soft its camera's picture is, in pixels: from, over
STRIPES = 0.0                           # how much its columns differ
VIEW = "1280 x 1024, in colour, 53 degrees wide"       # its camera, in words

FAR = 3.0                               # m: from there on it can be drawn simpler,
CELL = 0.0025                           # with corners this close made one, m
DARK = ((0, 0, -0.02, 0.07), (0, 0, -0.015, 0.03), 0.14)       # balls that darken what is near: its middle, each motor (from there), and all of it in one
FRONT_LAMP = (0.1282, 0.032, 0.034), (0.12782, 0.032, 0.034), 0.00046       # its lights: where each begins to shine, what of it glows (the chip
DOWN_LAMP = (0.009, 0, -0.0900), (0.009, 0, -0.08982), 0.00465              # ahead, the face of the lens below) and half as wide that is, m

# ---- flown by hand, in Play ------------------------------------------------------ #
# Mass and inertia are those of its XML file: change them together.
MASS, INERTIA = 1.7179, (0.0076, 0.0103, 0.0098)        # kg, kg m2
BLADES_AT = -0.0276                     # m, how high its propellers are drawn
ARM_LENGTH = 0.099                      # m from its middle to a motor, along both sides
TWIST = 0.0140                          # N m that a propeller twists it, for each N it lifts
COASTS = 1500.0                         # rpm a second that rubbing takes when a motor is switched off
EAGER = 1.5                             # how much more it asks of a motor than is needed, for its delay
ROUND = 12, 0.0839, 0.005               # balls around each propeller: how many, how far out, how large, m
KNOCKS = 0.04                           # N s with which a blade strikes something on
STANDS_AT = 0.0972                      # m, its middle when it stands
FEET = 0.05, 0.04                       # m from its middle, ahead and sideways
TALL = 0.2                              # m, so high must be free around it where it starts
NEEDS = 0.55, 0.42, 0.32                # m around it that should be free there, the best first
EDGE = 0.2, 0.12                        # m that it keeps from the end of the world, sideways and up
ZOOM, ZOOMS = 1.4, (0.45, 6.0)          # m, how far behind it one is, to begin with, and at least and at most
BESIDE = 0.07, 0.05                     # m sideways and up that must be free along the way to there
NEAREST, TIGHT = 0.3, 1.0               # m, never closer; with less room than this, right behind it
LOUD = 1.2                              # m, up to there it is as loud as can be
STREAM = 0.14, 0.84, 0.1, 0.12, 3.0, 0.5        # its air: how wide it begins, how far it stays strong, from where, how high it runs along the floor, how far it reaches, m; and for less lift than this there is none, N
TONES = 0, 0.16, 0.1, 1, 0.07, 0.05, 0.5, 0.04, 0.03, 0.42, 0.03, 0.02, 0.22, 0.02, 0.02, 0.12, 0.01, 0.01, 0.14    # how strong each multiple of one turn is: three blades pass three times
EYE_AT = 0.143, 0, 0.0275               # where its camera looks from, m


def _balls():
    """Its outside as small balls: x, y, z and how large, m. Those around the propellers are apart, see ROUND."""
    def two(x, y, z, r):
        return [(x, y, z, r), (x, -y, z, r)]

    def four(x, y, z, r):
        return two(x, y, z, r) + two(-x, y, z, r)
    return (four(ARM_LENGTH, ARM_LENGTH, -0.0135, 0.0168) + four(0.075, 0.075, 0.0035, 0.005)       # motors, arms
            + four(0.0605, 0.0705, 0, 0.005) + four(0.0605, 0.0705, 0.043, 0.005)                   # plates
            + four(0.0495, 0.0362, -0.0945, 0.0025)                                                 # feet
            + two(-0.0945, 0.0175, -0.0785, 0.005) + two(0.0305, 0.0175, -0.0785, 0.005)            # battery
            + [(-0.1, 0, -0.041, 0.0085), (0.009, 0, -0.0845, 0.0055)]                              # its plug, the board below
            + four(0.0275, 0.0275, 0.077, 0.005) + [(0, 0, 0.0831, 0.0255), (-0.076, 0, 0.058, 0.008)]      # scanner, receiver
            + two(0.0995, 0.0145, 0.0405, 0.005) + two(0.0995, 0.0145, 0.0165, 0.005) + [(0.122, 0.0325, 0.0355, 0.0085)]
            + [(0.1315, 0, 0.0275, 0.0195)])    # the camera's lens, as far as its picture begins: it never looks inside things


BALLS = _balls()

# ---- what it feels and hears --------------------------------------------------- #
FLOOR_SENSE = False                     # it knows its place by its scanner, not by looking at the floor

_GRAVITY = 9.81

# ---- motors ----------------------------------------------------------------- #
# T-Motor's table: thrust of one motor in grams, and what it takes in A, at 24 V (TM).
GRAMS = (0.0, 353.46, 478.74, 596.38, 758.30, 947.57, 1131.80, 1290.19, 1585.74, 1865.32, 2210.20, 2360.61)
AMPS = (0.3, 2.14, 3.31, 4.55, 6.71, 8.83, 11.29, 14.27, 20.64, 27.73, 36.73, 45.11)
RPM_LINEAR, RPM_SQUARE = -1.41895e-4, 6.7323e-8                 # to N: fits every row of it within 3 %
THRUST_MAX = 2.36061 * _GRAVITY          # N per motor, at 23.48 V (TM)
FULL_VOLTS = 23.48                      # with less, the motors get less fast, in proportion (COUNTED)
THRUST_MIN = 0.1                        # N, less than this counts as switched off (ESTIMATE)
SLOWS_BY_SQUARE = False                 # how they lose speed
SPEED_UP = SLOW_DOWN = 40.0             # per second, times the rpm still to gain or lose (COUNTED: from
                                        # the motor's resistance and what turns)
PROP_INERTIA = 2.1e-5                   # kg m2, propeller and the turning half of the motor (COUNTED)

# Time from the drone moving to the motors being told: gyroscope filter, serial line to the computer, the
# network on it, and back. In steps of the physics. (ESTIMATE)
COMMAND_DELAY = 0.008

# ---- battery ---------------------------------------------------------------- #
CELLS = 6
BATTERY_AH = 3.3
SAG_OHMS = 0.03                         # battery, leads and motor controller together (ESTIMATE)
REST_VOLTS = CELLS * np.array((3.00, 3.68, 3.73, 3.77, 3.79, 3.82, 3.87, 3.92, 4.00, 4.08, 4.20))   # (ESTIMATE: a usual LiPo)
AMPS_TOGETHER, KIT_AMPS = False, 1.0    # AMPS is for one motor
BOARD_AMPS = 0.0
BOARD_WATTS = 45.0                      # computer 28, scanner 6.5, camera 3, small boards, and what the power
                                        # module loses (HIK, MID, ESTIMATE)

# ---- air -------------------------------------------------------------------- #
DRAG = np.array([0.30, 0.30, 0.35])     # N per m/s along the drone's x, y, z (ESTIMATE)
PROP_RADIUS = 0.0889                    # m, 7 inch propellers
ROTOR_HEIGHT = -0.0276                  # m, their middle from the drone's own
GROUND_NEAREST = 0.13                   # m, the effect stops growing here (GPD, as much larger as the propellers)
GROUND_REACH = 1.0                      # m, above this it is under half a percent

# ---- 3D scanner (Livox Mid-360), on top ---------------------------------------- #
# It sees everything around, from 7 degrees below level to 52 above. The network gets the nearest thing in each of
# 48 x 8 directions: six pictures of 8 x 8, the first straight ahead, then on to the left.
SCANS = ("front", "front left", "back left", "back", "back right", "front right")
SCAN_WIDE = math.radians(360.0 / len(SCANS))
SCAN_LOW, SCAN_HIGH = math.radians(-7.0), math.radians(52.0)     # (MID)
SCAN_SECONDS = 0.1                      # one round of points (MID)
SCAN_MAX = 6.0                          # m the network is told in those pictures
SCAN_REACH = 40.0                       # m, how far it sees a dark surface (MID)
SCAN_BLIND = 0.1                        # m, nothing closer is seen (MID)
SCAN_ERROR = 0.02                       # m, and it grows to
SCAN_ERROR_NEAR = 0.03                  # this at 0.2 m (MID)
SCAN_POINTS = 200_000                   # a second, never the same way twice (MID). In training 15,360 of them, or it would take too long
# All its points together make a 3D map, see ../mapped.py. The network gets that over the camera's picture: how far away
# the map says that everything is.
MAP_CELL = 0.1                          # m, cubes of the map: as in the SUPER drone's own
MAP_FAR = 10.0                          # m, from here on all is equally far to the network
MAP_BEFORE = 10                         # rounds of the scanner before a flight begins: it has been on for a second

# ---- distance sensor (VL53L5CX), looking down ------------------------------------ #
# What is right below is out of the scanner's sight. See hardware.py for how it behaves.
_SIDE, _VIEW = 8, math.radians(45.0)    # zones each way, and how much it sees
DEPTHS = (*SCANS, "down")

# ---- camera (Hikrobot MV-CA013-21UC, 6 mm lens) --------------------------------- #
# 1280 x 1024 pixels, all taken at the same moment. The network gets all of it, in colour, shrunk to 100 x 80.
EYE_SECONDS = 1 / 30                    # between pictures. It can do 210 a second (HIK); FAST-LIVO2 takes every third
EYE_READ = 0.0                          # s from the top row to the bottom one: all at once (HIK)
EYE_LIGHT = 0.02                        # s it collects light at most (ESTIMATE: longer blurs); less when it is bright
EYE_DELAY = 0.02                        # from taking it to the drone acting on it: 5 ms to read (HIK), the rest ESTIMATE
EYE_HALF = 512 / 1293.6                 # half of what it sees up and down, a metre away: 21.6 degrees (CAL)
EYE_SHAPE = 1280 / 1024                 # how much wider that is: 26.3 degrees to each side
EYE_COLOUR = True                       # behind every four pixels one red, two green and one blue filter
EYE_BEND = 0.00103                      # how much the lens bends it (HIK)
EYE_GREY = 0x3C / 255                   # how bright its own exposure makes a picture (ESTIMATE)
EYE_PACE = 1.0 - math.exp(-4.0 * EYE_SECONDS)       # how quickly it adjusts (ESTIMATE)
EYE_AMPLIFY = 10 ** (15.0 / 20) * 3.0   # at most: 15 dB in the camera (HIK), 3 times in the computer (ESTIMATE)
# Noise, in electrons. At best the signal is 39.8 dB over its noise, which is then that of light itself: a full
# pixel holds the square of that. Its range is 59.6 dB (HIK).
EYE_FULL = 10 ** (39.8 / 10)
EYE_BEFORE, EYE_AFTER = (EYE_FULL / 10 ** (59.6 / 20)) ** 2, 0.0        # squared
EYE_PIXELS = 1024                       # from top to bottom, before they are averaged into the network's
# How full a pixel gets per cd/m2 it looks at, collecting light for as long as it can: an f/2.8 lens (HIK) that
# passes 90 % (ESTIMATE), pixels of 4.8 um (HIK), and 1.5e15 electrons per m2 for each lux second, behind their
# colour filters (ESTIMATE). In less light it amplifies, noise and all.
EYE_FILL = math.pi * 0.9 / (4 * 2.8 ** 2) * EYE_LIGHT * 4.8e-6 ** 2 * 1.5e15 / EYE_FULL

# ---- lights: two white LEDs, one ahead and one down, see hardware.py ------------ #
LAMP_AMPS = 0.35 * 2.9 / (0.85 * 22.2)  # each, out of the battery, through a driver that loses 15 % (ESTIMATE)
LAMP_VOLTS = 17.0, 18.0                 # of the battery: out, and from here on full (ESTIMATE)

# ---- position estimate ------------------------------------------------------- #
# FAST-LIVO2 on the drone's computer builds a map from scanner, camera and motion sensor and finds the drone in it, in
# the dark as well. It is not run here: this is by how much it is off. It was measured to be off by 4.4 cm on average,
# 4.6 cm in a large dark room (LIVO); how that is spread out and how quickly it changes is an ESTIMATE.
PLACE_ERROR, PLACE_SECONDS = 0.044 / math.sqrt(3), 4.0         # m, each way
SPEED_ERROR, SPEED_SECONDS = 0.04, 0.3          # m/s, each way (ESTIMATE)
TILT_ERROR, TILT_SECONDS = math.radians(0.4), 5.0              # rad (ESTIMATE)
SPIN_JITTER = 0.05                      # rad/s, gyroscope noise with the motors running (ESTIMATE)


# ---- the scanner in Play, see ../../flying/scan.cpp ------------------------------------ #
# Where it is on the drone, how low and high it looks, from where to where it sees, its errors (far and near), its points a second
# and rounds; how wrong the drone is about its place and how quickly that changes; and the cubes of the map that is shown there.
SCANNER = (0.0, 0.0, 0.0875, SCAN_LOW, SCAN_HIGH, SCAN_BLIND, SCAN_REACH, SCAN_ERROR, SCAN_ERROR_NEAR, SCAN_POINTS, SCAN_SECONDS,
           PLACE_ERROR, PLACE_SECONDS, 0.05)

# ---- its Blender model, see ../../blender/look_of.py ------------------------------- #
LOOK_PRINTED = ("drone_carbon", "foil")         # with a colour of your own, what is printed on these stays
_LOOKS = {"nickel": "motors", "propeller": "propellers", "foil": "battery", "foil_plain": "battery", "housing": "camera", "shell": "scanner"}


def look_part(material, place):
    """Which part something of this material there belongs to, or None. The frame is one piece: its legs reach down, its arms out."""
    if material == "drone_carbon":
        return "legs" if place[2] < -0.0325 else "arms" if min(abs(place[0]), abs(place[1])) > 0.048 else "base"
    return _LOOKS.get(material)


def look_turns(material, away):
    """Whether it turns with a propeller, ``away`` m from the motor's axis: as its "middle", its "blades" or not (None)."""
    return None if material not in ("propeller", "nut") else "blades" if away > 0.0085 else "middle"


def part_of(material, place):
    """Which part something in its XML file belongs to, or None."""
    return material if material in PARTS else None


def depth_rays():
    """(7, 64, 4, 3) directions in the drone's frame, 4 rays per zone. Zones go row by row from the top left, as
    seen looking out: the six pictures of the scanner, then the one down, with ahead at its top."""
    zones, out = np.arange(_SIDE), []
    parts = [(a, b) for a in (0.25, 0.75) for b in (0.25, 0.75)]
    high = SCAN_HIGH - (SCAN_HIGH - SCAN_LOW) / _SIDE * (zones[:, None, None] + np.array([a for a, _ in parts]))
    left = SCAN_WIDE / 2 - SCAN_WIDE / _SIDE * (zones[None, :, None] + np.array([b for _, b in parts]))
    high, left = np.broadcast_arrays(high, left)
    for k in range(len(SCANS)):
        turn = left + k * SCAN_WIDE
        out.append(np.stack((np.cos(high) * np.cos(turn), np.cos(high) * np.sin(turn), np.sin(high)), -1).reshape(-1, 4, 3))
    zone = _VIEW / _SIDE
    a, b = (np.array([one[k] for one in parts]) for k in (0, 1))
    ahead = np.tan(_VIEW / 2 - zone * (zones[:, None, None] + a))
    side = np.tan(_VIEW / 2 - zone * (zones[None, :, None] + b))
    ahead, side = np.broadcast_arrays(ahead, side)
    down = np.stack((ahead, side, -np.ones_like(ahead)), -1).reshape(-1, 4, 3)
    out.append(down / np.linalg.norm(down, axis=-1, keepdims=True))
    return np.array(out)


def scan_ways(many, rng):
    """(many, 6, 64, 4, 3) directions of as many rounds of the scanner, in the drone's frame, sorted as in depth_rays: it
    never looks exactly the same way twice."""
    high = SCAN_HIGH - (SCAN_HIGH - SCAN_LOW) / _SIDE * (np.arange(_SIDE)[:, None, None] + (np.array((0, 0, 1, 1)) + rng.random((many, len(SCANS), _SIDE, _SIDE, 4))) / 2)
    left = SCAN_WIDE / 2 - SCAN_WIDE / _SIDE * (np.arange(_SIDE)[:, None] + (np.array((0, 1, 0, 1)) + rng.random(high.shape)) / 2)
    left += SCAN_WIDE * np.arange(len(SCANS))[:, None, None, None]
    return np.stack((np.cos(high) * np.cos(left), np.cos(high) * np.sin(left), np.sin(high)), -1).reshape(many, len(SCANS), -1, 4, 3)


def scan_read(metres, rng):
    """How far the scanner says each ray (...) got, inf where it sees nothing. ``metres``: how far it did."""
    error = np.interp(metres, (0.2, 1.0), (SCAN_ERROR_NEAR, SCAN_ERROR))
    return np.where((metres < SCAN_BLIND) | (metres >= SCAN_REACH), np.inf, metres + error * rng.normal(size=metres.shape))


def scan_pictures(read):
    """(k, 64) the nearest thing in each zone, 0 where that is further than SCAN_MAX, up to 1 for touching. ``read``
    (k, 64, 4): see scan_read."""
    return np.clip(1.0 - read.min(axis=2) / SCAN_MAX, 0.0, 1.0)


def amps_for(newtons):
    """What the motors take out of the battery to give this much each, (..., 4) to (...)."""
    return np.interp(1000.0 / _GRAVITY * newtons, GRAMS, AMPS).sum(axis=-1)


def board_amps(volts):
    """What all but the motors and lights takes."""
    return BOARD_WATTS / volts


def thrust_left(volts):
    """(n,) newtons one motor can still give at this voltage."""
    from .. import hardware as hw
    return hw.thrust_at(hw.MAX_RPM * np.clip(volts / FULL_VOLTS, 0.0, 1.0))


def follow(rpm, goal, h, pace=1.0):
    """Propeller speeds ``h`` seconds on."""
    return goal + (rpm - goal) * np.exp(-np.where(goal >= rpm, SPEED_UP, SLOW_DOWN) * pace * h)


class Estimate:
    """The error in where ``n`` drones think they are."""

    def __init__(self, n: int):
        self.pos, self.drift, self.tilt = (np.zeros((n, 3)) for _ in range(3))

    def start(self, i: int, height: float, rng):
        for error, size in ((self.pos, PLACE_ERROR), (self.drift, SPEED_ERROR), (self.tilt, TILT_ERROR)):
            error[i] = size * rng.normal(size=3)

    def vel(self, true_vel):
        """The error in speed."""
        return self.drift

    def step(self, dt: float, height, true_vel, lux, rng):
        for error, size, seconds in ((self.pos, PLACE_ERROR, PLACE_SECONDS), (self.drift, SPEED_ERROR, SPEED_SECONDS), (self.tilt, TILT_ERROR, TILT_SECONDS)):
            keep = math.exp(-dt / seconds)
            error *= keep
            error += size * math.sqrt(1.0 - keep ** 2) * rng.normal(size=error.shape)
