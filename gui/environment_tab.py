"""The Environment section of the Trainer tab: the world the drones train in.

Surroundings and drones are the same for every training stage. The others belong to the
stage, so flight_tab.py saves and restores those.
"""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QVBoxLayout, QWidget

from drone_nn.config import ENV_DEFAULTS
from drone_nn.stages import ENV

from .common import caption
from .fields import get, grid, number, on_change, put
from .surroundings import Surroundings


class EnvironmentTab(QWidget):
    changed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        d = ENV_DEFAULTS
        self.rooms = Surroundings("200 at a time. Every flight is in another one, and each is replaced "
                                  "by a new one after 20 flights.")
        self.inputs = {
            "drones": number(d["drones"], 1, 512),
            "lamp_failure": number(d["lamp_failure"], 0, 100, step=5, suffix=" %", tip=(
                "How many flights have one of the drone's two lights fail, or both: out, "
                "flickering or dim, from the start or during the flight. The lights only come "
                "on in dark rooms.")),
            "center_lines": number(d["center_lines"], 1.0, 40.0, 1, 0.5, " °", tip=(
                "How far each of the two upright lines in the drone's picture is from its middle. It earns "
                "points while the future target, a red dot in that picture, is between them.")),
        }
        d = ENV
        self.stage_inputs = {
            "target_distance": number(d["target_distance"], 0.2, 10.0, 1, 0.1, " m",
                                      tip="Furthest a new target appears from the drone."),
            "reach_radius": number(d["reach_radius"], 0.02, 2.0, 2, 0.01, " m", tip=(
                "How close counts as being at the target.")),
            "hold_time": number(d["hold_time"], 0.0, 30.0, 1, 0.1, " s", tip=(
                "How long it must stay there before the target counts as reached. When "
                "landing: how long it must stand still, switched off.")),
            "flight_time": number(d["flight_time"], 1.0, 300.0, 1, 1.0, " s"),
            "wind": number(d["wind"], 0.0, 10.0, 1, 0.5, " m/s", tip=(
                "Strongest steady wind. Each flight gets its own direction, strength "
                "and gusts.")),
            "weak_motor": number(d["weak_motor"], 0, 50, 1, 5, " %", tip=(
                "Most of its thrust that one motor can lose, from the start or during the "
                "flight. One flight in five keeps four good motors.")),
        }
        labels = ("Drones at once (next start)", "Light failure", "Center lines (to each side)", "Target distance", "Reach radius",
                  "Hold time", "Flight time limit", "Wind strength", "Weak motor")
        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(10)
        col.addWidget(self.rooms)
        col.addWidget(grid(zip(labels, [*self.inputs.values(), *self.stage_inputs.values()])))
        note = caption("Each stage keeps its own values, except the environment with its settings, the number "
                       "of drones, light failure and center lines. Changes apply to running training right away, but the number "
                       "of drones from the next start. Changing the stage or these values starts "
                       "a new best to beat, because the old one no longer compares. The previous "
                       "best model is kept as a backup.")
        note.setWordWrap(True)
        col.addWidget(note)
        self.rooms.changed.connect(self.changed)
        for widget in self.inputs.values():
            on_change(widget, self.changed.emit)

    def values(self):
        return {**self.rooms.values(), **{k: get(w) for k, w in self.inputs.items()}}

    def persist(self):
        return {"rooms": self.rooms.persist(), **{k: get(w) for k, w in self.inputs.items()}}

    def restore(self, saved):
        self.rooms.restore(saved.get("rooms"))
        for key, widget in self.inputs.items():
            put(widget, saved.get(key))
