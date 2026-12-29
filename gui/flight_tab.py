"""Trainer tab: watch the drone, set up its world, tune the training and follow its progress."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)

from drone_nn.config import CONTROL_RATES, ENV_DEFAULTS, PPO_DEFAULTS
from drone_nn.model_backup import list_backups
from drone_nn.stages import KEYS, OPTIONAL, PENALTIES, REWARDS, STAGES

from .common import (
    NoWheelComboBox, ThinSplitter, caption, field, fmt_float, fmt_int, make_tile,
)
from .fields import choice, fold, get, grid, number, on_change, put, with_switch
from .preview_panel import PreviewPanel

REWARD_LABELS = {
    "progress": "Getting closer to the target (per metre)",
    "near": "Being at the target (per second)",
    "center": "Future target between the two lines (per second)",
    "reached": "Target reached, or landed (each)",
}
PENALTY_LABELS = {
    "crash": "Crash (each)",
    "floor": "Standing on the floor (per second)",
    "off_center": "Future target not between the two lines (per second)",
    "tilt": "Tilting (per second at 90 degrees)",
    "spin": "Spinning (per second, per rad/s)",
    "jerk": "Jerky motors (per full-range change)",
}
TILES = (
    ("flights", "Flights"),
    ("updates", "Updates"),
    ("per_minute", "Flights per minute"),
    ("targets", "Targets reached (average per flight)"),
    ("crashes", "Crashes (of recent flights)"),
    ("distance", "Distance to target (average)"),
    ("seconds", "Flight time (average)"),
    ("score", "Score (average per flight)"),
    ("best", "Best to beat (targets - between lines - crashes)"),
)


def _percent(v):
    return f"{100 * float(v):.0f}%"


def _best(v):
    if not v:
        return "--"
    return " - ".join((f"{v['targets']:.2f}", _percent(v["between"]) if "between" in v else "--", _percent(v["crashes"])))


TILE_FORMATS = {
    "flights": fmt_int, "updates": fmt_int,
    "per_minute": lambda v: fmt_float(v, 1), "targets": fmt_float,
    "crashes": _percent, "distance": lambda v: f"{float(v):.2f} m",
    "seconds": lambda v: f"{float(v):.1f}s", "score": lambda v: fmt_float(v, 1),
    "best": _best,
}


class _BackupCombo(NoWheelComboBox):
    """The backups dropdown; it re-reads the folder each time it opens."""

    def refresh(self):
        current = self.currentText()
        self.clear()
        self.addItems(list_backups())
        self.setCurrentIndex(max(0, self.findText(current)))

    def showPopup(self):
        self.refresh()
        super().showPopup()


class FlightTab(QWidget):
    changed = Signal()
    backup_clicked = Signal()
    delete_clicked = Signal()
    restore_clicked = Signal(str)

    def __init__(self, play_button, environment, parent=None):
        super().__init__(parent)
        self.stats = {}                 # the last numbers of this drone's training
        self.others = {}                # and of the other drones, by their keys
        self.split_sizes = []           # last real sizes (Qt says 0 while hidden)
        self.inputs = {}                # name in the settings file -> widget
        self.folds = {}
        self.weights = {}               # reward key -> (spin box, On tick)
        self.environment = environment
        self.stages = {key: self._usual(key) for key in KEYS}   # the values of each stage
        self.shown = None               # the stage whose values are on screen

        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(10)
        header = QHBoxLayout()
        header.addStretch(1)
        header.addWidget(play_button)
        col.addLayout(header)

        self.preview = PreviewPanel()
        self.preview.changed.connect(self.changed)
        right = QWidget()
        side = QVBoxLayout(right)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(8)
        side.addWidget(self._build_stage())
        self._add_fold(side, "Environment", environment)
        self._add_fold(side, "Advanced PPO", self._build_ppo())
        self._add_fold(side, "Rewards", self._build_weights(
            REWARDS, REWARD_LABELS))
        self._add_fold(side, "Penalties", self._build_weights(
            PENALTIES, PENALTY_LABELS))
        self._add_fold(side, "Settings", self._build_settings())
        side.addWidget(self._build_tiles())
        side.addStretch(1)
        for label in right.findChildren(QLabel):
            label.setWordWrap(True)     # long captions must not block the splitter

        self.split = ThinSplitter(Qt.Horizontal)
        self.split.setChildrenCollapsible(False)
        self.split.setHandleWidth(28)
        self.split.addWidget(self.preview)
        self.split.addWidget(right)
        self.split.setStretchFactor(0, 1)
        self.split.setStretchFactor(1, 2)
        self.split.splitterMoved.connect(lambda *_: self.changed.emit())
        col.addWidget(self.split)

        col.addWidget(self._build_backups())
        self.status = QLabel("")
        self.status.setObjectName("status")
        self.status.setWordWrap(True)
        col.addWidget(self.status)

        for widget in self.inputs.values():
            on_change(widget, self.changed.emit)
        for widget in (*self.environment.stage_inputs.values(),
                       *(part for pair in self.weights.values() for part in pair)):
            on_change(widget, self._keep)
        self._show_stage()
        self.stage.currentIndexChanged.connect(self._on_stage)

    # ---- building -------------------------------------------------------- #
    def _add_fold(self, layout, name, content):
        box, self.folds[name] = fold(name, content, self.changed.emit)
        layout.addWidget(box)

    def _build_stage(self):
        self.stage = choice(
            {f"{n + 1}. {stage.name}": stage.key for n, stage in enumerate(STAGES)}, KEYS[0],
            tip=("What the drones learn now. The network carries on with what it knows; "
                 "switch when you feel it has mastered this one."))
        self.inputs["practise"] = number(ENV_DEFAULTS["practise"], 0, 90, step=5, suffix=" %", tip=(
            "How many flights repeat an earlier stage, so it does not forget. They do not "
            "count in the numbers below. 0 turns it off."))
        reset = QPushButton("Reset stage")
        reset.setCursor(Qt.PointingHandCursor)
        reset.setToolTip("Put this stage's environment values, rewards and penalties back to "
                         "how they were.")
        reset.clicked.connect(lambda *_: self._reset_stage())
        host = QWidget()
        row = QHBoxLayout(host)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        row.addWidget(field("Training stage", self.stage), 2)
        row.addWidget(field("Practise earlier stages", self.inputs["practise"]), 1)
        row.addWidget(reset, 0, Qt.AlignBottom)
        return host

    def _build_ppo(self):
        d = PPO_DEFAULTS
        self.ppo = {
            "gamma": number(d["gamma"], 0.0, 1.0, 4, 0.001, tip=(
                "How much later rewards count. Closer to 1 looks further ahead.")),
            "gae_lambda": number(d["gae_lambda"], 0.0, 1.0, 3, 0.01),
            "clip_coef": number(d["clip_coef"], 0.01, 1.0, 3, 0.01),
            "ent_coef": number(d["ent_coef"], 0.0, 1.0, 4, 0.001, tip=(
                "Rewards the network for keeping its motor choices varied.")),
            "vf_coef": number(d["vf_coef"], 0.0, 10.0, 3, 0.05),
            "update_epochs": number(d["update_epochs"], 1, 50),
            "minibatches": number(d["minibatches"], 1, 64),
            "max_grad_norm": number(d["max_grad_norm"], 0.01, 100.0, 2, 0.1),
        }
        labels = ("Gamma", "GAE lambda", "Clip coef", "Entropy coef", "Value coef",
                  "Update epochs", "Minibatches", "Max grad norm")
        self.inputs.update({f"ppo_{k}": w for k, w in self.ppo.items()})
        return grid(zip(labels, self.ppo.values()))

    def _build_weights(self, defaults, labels):
        cells = []
        for key, value in defaults.items():
            box = number(value, 0.0, 1000.0, 4, 0.1)
            cell, on = with_switch(box)
            self.weights[key] = (box, on)
            cells.append((labels[key], cell))
        return grid(cells)

    def _build_settings(self):
        d = PPO_DEFAULTS
        self.ppo["lr"] = number(d["lr"], 0.00001, 1.0, 5, 0.00005)
        self.ppo["rollout"] = number(d["rollout"], 16, 8192, step=32)
        self.control_hz = choice(
            {f"{hz} per second": hz for hz in CONTROL_RATES},
            ENV_DEFAULTS["control_hz"], tip=(
                "How often the network sets the motors. Used from the next start."))
        for key in ("lr", "rollout"):
            self.inputs[f"ppo_{key}"] = self.ppo[key]
        self.inputs["control_hz"] = self.control_hz
        return grid([
            ("Learning rate", self.ppo["lr"]),
            ("Batch size (rollout length)", self.ppo["rollout"]),
            ("Decisions (next start)", self.control_hz),
        ])

    def _build_tiles(self):
        host = QWidget()
        lay = QGridLayout(host)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(8)
        self.tiles = {}
        for i, (key, text) in enumerate(TILES):
            tile = make_tile(text)
            self.tiles[key] = tile["value"]
            lay.addWidget(tile["frame"], i // 3, i % 3)
            lay.setColumnStretch(i % 3, 1)
        return host

    def _build_backups(self):
        host = QWidget()
        row = QHBoxLayout(host)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(8)
        row.addStretch(1)
        self.backups = _BackupCombo()
        self.backups.setMinimumWidth(240)
        self.backups.setToolTip("Saved backups, newest first.")
        self.backups.refresh()
        restore = QPushButton("Restore")
        restore.setToolTip("Put the chosen backup's models back. The current ones are "
                           "backed up first.")
        restore.clicked.connect(
            lambda *_: self.restore_clicked.emit(self.backups.currentText()))
        backup = QPushButton("Back up now")
        backup.clicked.connect(lambda *_: self.backup_clicked.emit())
        delete = QPushButton("Delete latest")
        delete.setToolTip("Start over: the next training begins with a new network.")
        delete.clicked.connect(lambda *_: self.delete_clicked.emit())
        for widget in (caption("Backups"), self.backups, restore, backup, delete):
            row.addWidget(widget)
        for button in (restore, backup, delete):
            button.setCursor(Qt.PointingHandCursor)
        return host

    # ---- settings --------------------------------------------------------- #
    def env_values(self):
        return {"control_hz": get(self.control_hz), "stage": get(self.stage),
                "practise": get(self.inputs["practise"])}

    def ppo_values(self):
        return {k: get(w) for k, w in self.ppo.items()}

    def stage_settings(self):
        """Of every stage. A switched-off reward or penalty counts as 0."""
        return {key: {"env": dict(kept["env"]),
                      "rewards": {k: value if on else 0.0
                                  for k, (value, on) in kept["weights"].items()}}
                for key, kept in self.stages.items()}

    @staticmethod
    def _usual(key):
        """How a stage starts out."""
        stage = STAGES[KEYS.index(key)]
        return {"env": dict(stage.env),
                "weights": {k: [value, k not in OPTIONAL] for k, value in stage.rewards.items()}}

    def _show_stage(self):
        """Fill the inputs with the values of the chosen stage."""
        self.shown = None                       # not changes by the user
        key = get(self.stage)
        kept, goal = self.stages[key], STAGES[KEYS.index(key)].goal
        for k, widget in self.environment.stage_inputs.items():
            put(widget, kept["env"][k])
        for k, (box, on) in self.weights.items():
            put(box, kept["weights"][k][0])
            put(on, kept["weights"][k][1])
        self.environment.stage_inputs["target_distance"].setEnabled(
            goal not in ("above", "height", "fall"))
        self.preview.set_fixed_start(goal == "above")
        self.shown = key

    def _keep(self):
        if self.shown is None:
            return
        self.stages[self.shown] = {
            "env": {k: get(w) for k, w in self.environment.stage_inputs.items()},
            "weights": {k: [get(box), get(on)] for k, (box, on) in self.weights.items()}}
        self.changed.emit()

    def _on_stage(self):
        self._show_stage()
        self.changed.emit()

    def _reset_stage(self):
        self.stages[get(self.stage)] = self._usual(get(self.stage))
        self._on_stage()

    def persist(self):
        sizes = self.split.sizes()
        if self.split.isVisible() and min(sizes) > 0:
            self.split_sizes = sizes
        return {"inputs": {k: get(w) for k, w in self.inputs.items()},
                "preview": self.preview.persist(),
                "stage": get(self.stage), "stages": self.stages,
                "open_folds": [n for n, body in self.folds.items()
                               if not body.isHidden()],
                "split": self.split_sizes, "stats": self.stats, "other_stats": self.others}

    def restore(self, saved):
        self.preview.restore(saved.get("preview") or {})
        inputs = saved.get("inputs", {})
        for key, widget in self.inputs.items():
            put(widget, inputs.get(key))
        for key, kept in (saved.get("stages") or {}).items():
            if key in self.stages:
                for section, values in self.stages[key].items():
                    values.update({k: v for k, v in (kept.get(section) or {}).items() if k in values})
        put(self.stage, saved.get("stage"))
        self._show_stage()
        for name, body in self.folds.items():
            body.setVisible(name in saved.get("open_folds", []))
        split = saved.get("split")
        if isinstance(split, list) and len(split) == 2 and min(split) > 0:
            self.split_sizes = split
            self.split.setSizes(split)
        self.others = dict(saved.get("other_stats") or {})
        self.set_stats(saved.get("stats", {}))

    def set_drone(self, before, now):
        """Another drone was chosen: its own numbers, models and backups."""
        self.others[before], stats = self.stats, self.others.pop(now, {})
        self.stats, self.preview.average = {}, "--"
        for value in self.tiles.values():
            value.setText("--")
        self.set_stats(stats)
        self.backups.refresh()
        self.preview.set_drone(before)

    # ---- progress ----------------------------------------------------------- #
    def set_stats(self, msg):
        """Show one trainer report; keys it leaves out stay as they are."""
        new = {k: msg[k] for k in self.tiles if k in msg}
        for key, value in new.items():
            self.tiles[key].setText(TILE_FORMATS[key](value))
        if new:
            self.preview.average = self.tiles["score"].text()
            self.stats = {**self.stats, **new}
            self.changed.emit()         # so the last values survive a restart
        if "status" in msg:
            self.set_status(str(msg["status"]))

    def set_status(self, text, invalid=False):
        self.status.setText(text)
        self.status.setProperty("invalid", "true" if invalid else "false")
        self.status.style().unpolish(self.status)
        self.status.style().polish(self.status)
