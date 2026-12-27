"""What can be chosen about each kind of surroundings, and what a room made that way is called.

A new kind of room (plan.py in the asset library) gets a line in SETTINGS with the settings that
mean something there. "" always means: random.
"""

from __future__ import annotations

import re

# What the settings in SETTINGS can be, "" left out.
TIMES = ("morning", "midday", "overcast", "sunset", "dusk", "night-bulbs", "night-strips",
         "work-light", "moonlight", "street-light")     # the lighting conditions of conditions.py
LIGHTS = ("steady", "flicker", "dim", "fade", "dark", "storm")      # see room_light.py
SIZES, CLUTTERS = ("small", "large"), ("tidy", "messy")
GARDENS, UPKEEPS = ("bare", "part", "garden"), ("neat", "lived-in", "overgrown")         # garden_plan.py there
LAYOUTS = ("box", "l-shape", "two-rooms", "side-rooms", "corridor", "divided",
           "kitchen-side", "back-rooms", "hall", "hallway")          # layouts.py in the asset library

SETTINGS = {"Workshop": ("time_of_day", "room_light", "odd_light", "layout", "room_size", "clutter", "garden", "upkeep")}
KINDS = tuple(SETTINGS)
DEFAULTS = {"time_of_day": "", "room_light": "", "odd_light": 40, "layout": "", "room_size": "", "clutter": "", "garden": "", "upkeep": ""}
SHAPES = (("time_of_day", "condition", TIMES), ("room_size", "size", SIZES), ("clutter", "clutter", CLUTTERS), ("layout", "layout", LAYOUTS),
          ("garden", "garden", GARDENS), ("upkeep", "upkeep", UPKEEPS))

NAMED = re.compile(r"(%s)-(\d+)((?:_[a-z-]+)*)" % "|".join(KINDS))


def shape(settings: dict) -> dict:
    """What the room maker has to know, for plan.make: the light is not part of it."""
    return {word: settings.get(key) if settings.get(key) in known else None for key, word, known in SHAPES}


def timeless(folder: str) -> str:
    """The same place without its time of day: the engine can give it any."""
    kind, seed, made = named(folder)
    return "_".join([f"{kind}-{seed}", *(one for word, one in made.items() if one and word != "condition")])


def name(kind: str, seed: int, settings: dict) -> str:
    """The folder of such a room."""
    return "_".join([f"{kind}-{seed}", *(one for one in shape(settings).values() if one)])


def named(folder: str):
    """The other way round: (kind, number, shape), or None when it is not a room's name."""
    found = NAMED.fullmatch(folder)
    if not found:
        return None
    words = found[3].split("_")[1:]
    made = {word: next((one for one in words if one in known), None) for _, word, known in SHAPES}
    return found[1], int(found[2]), made
