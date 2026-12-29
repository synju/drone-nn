"""The drones to choose from: every file here is one, and is in the app's dropdown by its NAME. It has the drone's figures
and what only that drone has. The rest of the app gets those through ../hardware.py and ../config.py, always of the chosen
one, and so does the engine for flying it by hand, see told().

Another process (the trainer, the preview's flyers) flies the one that the app had chosen when it was started.
How to add one is in ../../README.md, "Adding a drone".
"""

from __future__ import annotations

import importlib
import os
import pkgutil

import numpy as np

FIRST = "super"                         # until another is chosen
KEYS = sorted((one.name for one in pkgutil.iter_modules(__path__)), key=lambda name: (name != FIRST, name))
CHOSEN = "DRONE_NN_DRONE"               # in the environment, for other processes
LOOKS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "assets", "looks")


def named(key: str):
    return importlib.import_module(f"{__name__}.{key}")


def key() -> str:
    """Of the chosen one."""
    chosen = os.environ.get(CHOSEN)
    return chosen if chosen in KEYS else FIRST


def now():
    return named(key())


def choose(which: str):
    """Only while nothing flies: a running trainer or preview would have half of one and half of the other."""
    from .. import hardware
    os.environ[CHOSEN] = which if which in KEYS else FIRST
    hardware.take(now())


# What the engine needs to fly and show one (../../flying/kind.cpp reads it): its names there, and what they are here.
_TOLD = {
    "mass": "MASS", "arm": "ARM_LENGTH", "blade": "PROP_RADIUS", "blades_at": "BLADES_AT", "twist": "TWIST", "inertia": "INERTIA",
    "linear": "RPM_LINEAR", "square": "RPM_SQUARE", "thrust_most": "THRUST_MAX", "thrust_idle": "THRUST_MIN", "prop_inertia": "PROP_INERTIA",
    "speed_up": "SPEED_UP", "slow_down": "SLOW_DOWN", "slows_by_square": "SLOWS_BY_SQUARE", "coasts": "COASTS", "eager": "EAGER", "full_volts": "FULL_VOLTS", "air": "DRAG",
    "grams": "GRAMS", "amps": "AMPS", "together": "AMPS_TOGETHER", "more_amps": "KIT_AMPS", "board_watts": "BOARD_WATTS", "board_amps": "BOARD_AMPS",
    "rest_volts": "REST_VOLTS", "sag_ohms": "SAG_OHMS", "battery_ah": "BATTERY_AH", "lamp_amps": "LAMP_AMPS", "lamp_volts": "LAMP_VOLTS",
    "ground_nearest": "GROUND_NEAREST", "ground_reach": "GROUND_REACH", "round": "ROUND", "balls": "BALLS", "knocks": "KNOCKS",
    "stands_at": "STANDS_AT", "feet": "FEET", "tall": "TALL", "needs": "NEEDS", "edge": "EDGE", "zoom": "ZOOM", "zooms": "ZOOMS", "beside": "BESIDE", "nearest": "NEAREST", "tight": "TIGHT", "loud": "LOUD",
    "stream": "STREAM", "tones": "TONES", "far": "FAR", "cell": "CELL", "dark": "DARK", "seat": "SEAT", "larger": "LARGER",
    "front_lamp": "FRONT_LAMP", "down_lamp": "DOWN_LAMP",
    "eye_at": "EYE_AT", "eye_half": "EYE_HALF", "eye_bend": "EYE_BEND", "eye_read": "EYE_READ", "eye_light": "EYE_LIGHT", "eye_fill": "EYE_FILL", "eye_amplify": "EYE_AMPLIFY",
    "eye_pixels": "EYE_PIXELS", "eye_full": "EYE_FULL", "eye_before": "EYE_BEFORE", "eye_after": "EYE_AFTER", "soft": "SOFT", "stripes": "STRIPES", "eye_shape": "EYE_SHAPE", "eye_colour": "EYE_COLOUR", "scanner": "SCANNER",
}


def _numbers(value):
    """All of them, however they are bundled."""
    if isinstance(value, (tuple, list, np.ndarray)):
        return [number for one in value for number in _numbers(one)]
    return [float(value)]


def told() -> bytes:
    """The chosen one, for the engine: a line for each figure, its name and its numbers; and where its look is."""
    drone = now()
    lines = [f"look {os.path.join(LOOKS, key())}", f"propellers {list(drone.PARTS).index('propellers')}"]
    for name, ours in _TOLD.items():
        lines.append(" ".join((name, *(f"{v:.9g}" for v in _numbers(getattr(drone, ours))))))
    return "\n".join(lines).encode()
