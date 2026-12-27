"""How the light in a room changes: lamps that flicker, fade or hardly shine, no light at all, or
lightning outside. The engine's daylight.cpp does the same for the Play tab.

A room has light from outside and light from its lamps, each worked out once at full strength.
What changes is how much there is of each. All figures here are ESTIMATES.
"""

from __future__ import annotations

import math

from .surroundings import LIGHTS

EVENING = 0.3, 60.0             # lux from outside when lamps misbehave, so that it matters
NIGHT = 0.01, 3.0               # lux from outside when it is dark
DIM = 0.03, 0.3                 # what is left of the lamps
FADE = 4.0, 20.0                # s from bright to bright again
FLASH = 20.0, 400.0             # lux in the room at the peak of a lightning stroke
BETWEEN = 2.0, 10.0             # s from one flash to the next
FALL = 0.06                     # s in which a stroke fades to a third


def choose(rng, wanted: str, odd: float) -> str:
    """The kind of light: the wanted one, or at random, ``odd`` percent of the time not a steady one."""
    if wanted in LIGHTS:
        return wanted
    return LIGHTS[1 + int(rng.integers(len(LIGHTS) - 1))] if 100.0 * rng.uniform() < odd else "steady"


def between(rng, low, high):
    return low * (high / low) ** rng.uniform()


class RoomLight:
    """``day``: how much of its usual light comes from outside. ``lamp``: the same of its lamps.
    ``flash``: lightning, as a part of the light an ordinary day would bring."""

    def __init__(self, kind: str, scene, keep: bool, rng):
        """``keep``: the time of day was chosen, so it stays. ``scene``: see room_view.py."""
        self.kind, self.rng = kind, rng
        self.day, self.lamp, self.flash = 1.0, float(scene.lit), 0.0
        self.changes = kind in ("flicker", "fade", "storm")
        self.left, self.strokes, self.turn = 0.0, 0, rng.uniform()
        self.period, self.low = between(rng, *FADE), 0.1 * rng.uniform()
        self.usual = max(scene.lux_day, 1.0)
        if kind == "steady":
            return
        if kind in ("dark", "storm"):
            self._outside(scene, NIGHT)
            self.lamp = 0.0
            self.left = 0.3 * between(rng, *BETWEEN)
            return
        if not keep:
            self._outside(scene, EVENING)
        self.lamp = between(rng, *DIM) if kind == "dim" else 1.0

    def _outside(self, scene, lux):
        self.day = min(1.0, between(self.rng, *lux) / (scene.night * self.usual))

    @property
    def now(self):
        return self.day, self.lamp, self.flash

    def step(self, dt: float):
        rng = self.rng
        self.left -= dt
        if self.kind == "fade":
            self.turn = (self.turn + dt / self.period) % 1.0
            self.lamp = self.low + (1.0 - self.low) * (0.5 + 0.5 * math.cos(2 * math.pi * self.turn)) ** 1.5
        elif self.kind == "flicker" and self.left <= 0:
            if self.lamp == 1.0:
                self.lamp, self.left = 0.35 * rng.uniform(), rng.exponential(0.07)
            else:                               # a few times in a row, then it holds for a while
                self.lamp, self.left = 1.0, rng.exponential(0.08 if rng.uniform() < 0.65 else 1.5)
        elif self.kind == "storm":
            self.flash *= math.exp(-dt / FALL)
            if self.flash * self.usual < 0.01:
                self.flash = 0.0
            if self.left <= 0:
                if not self.strokes:            # a new flash, of a few strokes
                    self.strokes, self.peak = 1 + int(rng.integers(4)), between(rng, *FLASH)
                self.strokes -= 1
                self.flash = max(self.flash, self.peak * rng.uniform(0.4, 1.0) / self.usual)
                self.left = rng.uniform(0.04, 0.15) if self.strokes else between(rng, *BETWEEN)


def sensed(scene, now):
    """(from outside, of the sun, of the lamps) as it really is, for cameras, light sensors and eyes. By
    moonlight that is far less than the room was worked out for."""
    day, lamp, flash = now
    return day * scene.night + flash, day * scene.night, lamp


def shown(now):
    """The same without that, for the nice view: it does that itself."""
    day, lamp, flash = now
    return day + flash, day, lamp
