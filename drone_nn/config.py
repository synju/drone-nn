"""Paths, default settings and the live settings file.

Settings travel as one plain dict {"env": {...}, "ppo": {...}, "stages": {key: {"env":
{...}, "rewards": {...}}}}, see stages.py for the last: the app passes it to the trainer at start and rewrites the live file whenever a control
changes, which a running trainer re-reads.
"""

from __future__ import annotations

import json
import os

from . import drones, surroundings
from .stages import KEYS, OPTIONAL, STAGES

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODELS_DIR = os.path.join(ROOT, "models")

PHYSICS_HZ = 500
CONTROL_RATES = (50, 100, 250)          # each divides PHYSICS_HZ
MAX_OBSTACLES = 12                      # how many the drones' XML files hold
BEST_WINDOW = 100                       # flights averaged for "best" and the tiles

ENV_DEFAULTS = {
    "surroundings": "Workshop",         # a kind of room, or "open" (not in the app); from each flight's next start
    "drones": 45,                       # next start
    "control_hz": 100,                  # next start
    "obstacles": 0,                     # on open ground only
    "stage": KEYS[0],                   # what is trained, from each flight's next start
    "practise": 20,                     # percent of flights that repeat earlier stages
    "lamp_failure": 20,                 # percent of flights in which one of its lights fails, or both
    "center_lines": 5.0,                # degrees from the middle of its picture to each of the two lines in it
    **surroundings.DEFAULTS,            # of the rooms, see there
}

PPO_DEFAULTS = {
    "lr": 3e-4,
    "rollout": 256,                     # decisions per drone per update
    "gamma": 0.99,
    "gae_lambda": 0.95,
    "clip_coef": 0.2,
    "ent_coef": 0.001,
    "vf_coef": 0.5,
    "update_epochs": 5,
    "minibatches": 8,
    "max_grad_norm": 0.5,
    "device": "cuda",                   # the graphics card; not in the app
}

# What a flight is judged under, with the values of its stage. When any of these change,
# "targets per flight" is no longer comparable, so the best-to-beat starts over.
TASK_KEYS = ("control_hz", "surroundings", "obstacles", "stage", *surroundings.DEFAULTS)


# ---- of the chosen drone, see drones/: each has its own network and backups ---- #
def xml_path() -> str:
    return os.path.join(ROOT, "drone_nn", drones.now().XML)


def flight_dir() -> str:
    return os.path.join(MODELS_DIR, drones.now().MODELS)


def backups_dir() -> str:
    return os.path.join(MODELS_DIR, drones.now().BACKUPS)


def latest_path() -> str:
    return os.path.join(flight_dir(), "latest.pt")


def best_path() -> str:
    return os.path.join(flight_dir(), "best.pt")


def default_settings() -> dict:
    return {"env": dict(ENV_DEFAULTS), "ppo": dict(PPO_DEFAULTS),
            "stages": {stage.key: {"env": dict(stage.env), "rewards": {k: 0.0 if k in OPTIONAL else v for k, v in stage.rewards.items()}}
                       for stage in STAGES}}


def _overlay(defaults: dict, given: dict) -> dict:
    """``defaults`` with its known keys from ``given``, as the default's type."""
    if not isinstance(given, dict):
        return defaults
    return {key: _overlay(value, given.get(key)) if isinstance(value, dict)
            else type(value)(given.get(key, value)) for key, value in defaults.items()}


def merge_settings(given: dict) -> dict:
    out = _overlay(default_settings(), given)
    if out["env"]["stage"] not in KEYS:
        out["env"]["stage"] = KEYS[0]
    return out


def config_dir() -> str:
    base = os.environ.get("XDG_CONFIG_HOME") or os.path.join(
        os.path.expanduser("~"), ".config")
    return os.path.join(base, "drone-nn")


def live_path() -> str:
    return os.path.join(config_dir(), "live.json")


def write_live(settings: dict) -> None:
    """Rewrite the live file, only when something changed."""
    path = live_path()
    text = json.dumps(settings, sort_keys=True)
    try:
        with open(path) as f:
            if f.read() == text:
                return
    except OSError:
        pass
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + ".tmp", "w") as f:
        f.write(text)
    os.replace(path + ".tmp", path)
