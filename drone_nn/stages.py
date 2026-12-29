"""The training stages, from taking off to landing on three motors, and a last one to get ready for a real drone.

``start``: on the "floor", in the "air", or "rough" (half on the floor, half thrown).
``goal``: hover "above" the start, facing the next spot, or hover at a random "height", at one "point" or a row of
"points", at points "behind" things, "land" on a spot, or come down after a "fall" out.
``env`` and ``rewards`` are where a stage begins; the app keeps changed values per stage.
"""

from __future__ import annotations

from typing import NamedTuple


class Stage(NamedTuple):
    key: str
    name: str
    start: str
    goal: str
    env: dict
    rewards: dict

    @property
    def lands(self):
        return self.goal in ("land", "fall")

    @property
    def draws_itself(self):
        """The red dot is where a real drone would draw it: where it thinks the next spot is."""
        return self.key == "real"


ENV = {
    "target_distance": 1.0,             # m, furthest a new target appears
    "reach_radius": 0.15,               # m
    "hold_time": 1.0,                   # s inside the radius to count as reached
    "flight_time": 15.0,                # s
    "wind": 0.0,                        # m/s
    "weak_motor": 0.0,                  # percent of its thrust one motor may lose
}

# Weights are all positive here; the env subtracts the penalties.
REWARDS = {
    "progress": 2.0,                    # per metre closer
    "near": 1.0,                        # per second at the target (fades with distance)
    "center": 0.5,                      # per second with the next spot between the two lines in its picture
    "reached": 5.0,                     # each target, or landing
}
PENALTIES = {
    "crash": 10.0,                      # each
    "floor": 0.5,                       # per second standing on the floor
    "off_center": 0.5,                  # per second without the next spot between the two lines
    "tilt": 0.2,                        # per second at 90 degrees
    "spin": 0.02,                       # per second, per rad/s of rotation
    "jerk": 0.05,                       # per full-range motor change
}
OPTIONAL = {"off_center"}               # switched off until you want them


def _stage(key, name, start, goal, env=(), rewards=()):
    return Stage(key, name, start, goal, {**ENV, **dict(env)}, {**REWARDS, **PENALTIES, **dict(rewards)})


STAGES = (
    _stage("hover", "Take off, hover and face the next spot", "floor", "above", {"hold_time": 3.0, "flight_time": 10.0}),
    _stage("height", "Hover at a random height", "floor", "height", {"hold_time": 5.0}),
    _stage("point", "Fly to a point and hover", "floor", "point", {"hold_time": 3.0}),
    _stage("points", "Several points in a row", "floor", "points",
           {"target_distance": 3.0, "flight_time": 30.0}),
    _stage("wind", "Wind and rough starts", "rough", "points",
           {"target_distance": 3.0, "flight_time": 30.0, "wind": 2.0}),
    _stage("weak", "A weak motor", "floor", "points",
           {"target_distance": 3.0, "flight_time": 30.0, "weak_motor": 25.0}),
    _stage("behind", "Points behind things", "floor", "behind",
           {"target_distance": 4.0, "flight_time": 60.0}),
    # Hovering over the spot must not pay better than landing on it.
    _stage("land", "Land and switch off", "air", "land",
           {"target_distance": 2.0, "hold_time": 0.5, "flight_time": 20.0},
           {"near": 0.0, "center": 0.0, "off_center": 0.0, "reached": 10.0, "floor": 0.0}),
    # On three motors it cannot help spinning, and coming down anywhere will do.
    _stage("dead", "A dead motor: come down safely", "air", "fall",
           {"reach_radius": 2.0, "hold_time": 0.5, "flight_time": 10.0},
           {"near": 0.0, "center": 0.0, "off_center": 0.0, "reached": 10.0, "floor": 0.0, "tilt": 0.0, "spin": 0.0}),
    # The last thing before a real one.
    _stage("real", "The red dot as on a real drone", "floor", "points",
           {"target_distance": 3.0, "flight_time": 30.0}),
)
KEYS = tuple(stage.key for stage in STAGES)
