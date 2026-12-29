"""Play tab: look around in random rooms, or fly the drone in them.

Our own engine makes the rooms (room_maker.py) and draws them (flying_view.py). One room
is always made ahead, so after the first the next one is there at once.
"""

from __future__ import annotations

import json
import os
import random
import re
import shutil
import sys

from PySide6.QtCore import QProcess, Qt, Signal
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import QCheckBox, QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from drone_nn import hardware as hw
from drone_nn import surroundings
from drone_nn.config import ROOT

from . import room_maker
from .common import NoWheelComboBox
from .fields import get
from .flying_view import RoomWithDrone
from .room_view import LIBRARY
from .gamepad import BACK, Gamepad
from .surroundings import Surroundings

ROOMS = os.path.join(ROOT, "shuffled")
MAKER = str(LIBRARY / "live.py")
WEATHERS = ((45, "clear"), (65, "clouds"), (67, "light-drizzle"), (70, "drizzle"), (74, "light-rain"), (77, "rain"), (79, "heavy-rain"), (80, "insane-rain"), (90, "fog"), (100, "banks"))       # how often, added up


def ours(name) -> bool:
    return isinstance(name, str) and bool(surroundings.named(name.removesuffix(".new")))


def usable(name, rooms=ROOMS) -> bool:
    """Is it there, and made by the room maker as it is now?"""
    if not ours(name) or name.endswith(".new"):
        return False
    try:
        with open(os.path.join(rooms, name, "room.json")) as file:
            about = json.load(file)
        made = 0 if about.get("rough") else about.get("version", 1)          # rough: stopped before it had its real light
        with open(MAKER) as file:
            return made == int(re.search(r"^VERSION = (\d+)", file.read(), re.M)[1])
    except (OSError, ValueError, TypeError):
        return False


class ShufflerTab(QWidget):
    changed = Signal()
    full_changed = Signal(bool)                 # the window hides what is around this tab

    def __init__(self, parent=None):
        super().__init__(parent)
        self.shown = self.ahead = None          # names of the room on screen and the next one
        self.outdated = None                    # the room last on screen, if it must be made again
        self.making = None                      # the one being made
        self.rough = None                       # the same, once it can be seen in a rough light
        self.waiting = False                    # is the user waiting for it?
        self.maker = self.command = None
        self.buffer, self.log = b"", []
        self.started = False                    # was it ever on screen?
        self.opened = None                      # the room that the engine has
        self.light, self.lamps = None, "steady"  # what was asked of the light, and how this room's behaves
        self.full = False
        self.gamepad = Gamepad(self._on_pad, self)
        self.pad = None

        self.rooms = Surroundings(columns=1, weather=True)
        self.rooms.changed.connect(self._on_rooms)
        self.wanted = self._shape()
        self.button = QPushButton("Shuffle")
        self.button.setObjectName("shuffle")
        self.button.setCursor(Qt.PointingHandCursor)
        self.button.setStyleSheet(
            "QPushButton#shuffle { background:#2f7fe0; border-color:#2f7fe0; padding:7px 14px;"
            " font-weight:600; }"
            "QPushButton#shuffle:hover:enabled { background:#3b82f6; border-color:#3b82f6; }"
            "QPushButton#shuffle:disabled { background:#2a3a50; border-color:#2a3a50; }")
        self.button.clicked.connect(self.shuffle)

        self.invert = QCheckBox("Invert camera up / down")
        self.invert.setChecked(True)
        self.invert.setCursor(Qt.PointingHandCursor)
        self.invert.setFocusPolicy(Qt.NoFocus)
        self.invert.setToolTip("Third person: turns around what the right stick up and down does to the camera")
        self.invert.toggled.connect(self._on_invert)

        self.detail = NoWheelComboBox()
        self.detail.addItems(["Low", "Medium", "High"])
        self.detail.setCurrentIndex(2)
        self.detail.setFocusPolicy(Qt.NoFocus)
        self.detail.setToolTip("Less is quicker and takes less memory. The room is loaded again")
        self.detail.currentIndexChanged.connect(self._on_detail)
        detail = QHBoxLayout()
        detail.addWidget(QLabel("Detail"))
        detail.addWidget(self.detail, 1)

        card = self.card = QFrame()
        card.setObjectName("tile")
        left = QVBoxLayout(card)
        left.setContentsMargins(12, 12, 12, 12)
        left.setSpacing(12)
        left.addWidget(self.rooms)
        left.addWidget(self.button)
        left.addLayout(detail)
        left.addWidget(self.invert)
        left.addStretch(1)

        self.view = RoomWithDrone()
        self.view.setMinimumHeight(380)
        self.view.say("Press Shuffle to make a room", True)
        self.view.changed.connect(self.changed)

        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(12)
        row.addWidget(card, 1)
        row.addWidget(self.view, 3)

        # Work whatever has the focus, but only while this tab is on screen. Shift: flying fast.
        for keys in ("F", "Shift+F"):
            key = QShortcut(QKeySequence(keys), self, self.toggle_full)
            key.setAutoRepeat(False)
        QShortcut(QKeySequence("M"), self, self.toggle_play).setAutoRepeat(False)
        # Only while flying: looking around needs S to go back.
        self.flying_keys = []
        for name, action in (("V", self.toggle_view), ("3", self.toggle_points),
                             ("C", self.toggle_controls), ("S", lambda: self.change_loud(10)),
                             ("Shift+S", lambda: self.change_loud(-10)),
                             ("Return", self.view.power),
                             ("Enter", self.view.power)):
            key = QShortcut(QKeySequence(name), self, action)
            key.setAutoRepeat(name.endswith("S"))
            key.setEnabled(False)
            self.flying_keys.append(key)
        self.leave = QShortcut(QKeySequence("Escape"), self, self.toggle_full)
        self.leave.setEnabled(False)

    def toggle_full(self):
        """The preview over the whole screen, or back."""
        self.full = not self.full
        self.leave.setEnabled(self.full)
        self.view.setFocus()                # before the card, which may have it, goes
        self.card.setVisible(not self.full)
        self.view.set_full(self.full)
        self.full_changed.emit(self.full)

    # ---- flying the drone --------------------------------------------------- #
    def toggle_play(self):
        self.view.play(not self.view.playing)
        self._tell_play()
        self.changed.emit()

    def _tell_play(self):
        playing = self.view.playing
        for key in self.flying_keys:
            key.setEnabled(playing)
        if playing and self.isVisible():
            self.gamepad.on()
            self.view.setFocus()
        else:
            self.gamepad.off()
            self.pad = None

    def _open(self):
        self.opened = self.shown
        self._tell_light()
        self.view.open(os.path.join(ROOMS, self.shown))

    def set_drone(self):
        """Another one was chosen: the same room, with that one in it."""
        was = self.view.engine is not None
        self.view.close_engine()
        self.view.set_drone()
        self.opened = None
        if was and self.shown and self.isVisible():
            self._open()
            self.view.pad(self.pad)

    def toggle_view(self):
        self.view.set_inside(not self.view.inside)
        self.changed.emit()

    def toggle_points(self):
        if hw.SCANS:
            self.view.set_points(not self.view.points)
            self.changed.emit()

    def toggle_controls(self):
        self.view.set_standard(not self.view.standard)
        self.changed.emit()

    def _on_invert(self, on):
        self.view.set_invert(on)
        self.changed.emit()

    def _on_detail(self, detail):
        self.view.set_detail(detail)
        self.changed.emit()

    def change_loud(self, by):
        self.view.set_loud(max(0, min(100, self.view.loud + by)))
        self.changed.emit()

    def _on_pad(self, state):
        if state and state[BACK] and not (self.pad and self.pad[BACK]):
            self.toggle_view()
        self.pad = state and list(state)
        self.view.pad(self.pad)

    # ---- the live view ---------------------------------------------------- #
    def showEvent(self, event):
        super().showEvent(event)
        self.view.rest(False)
        if not self.started:                    # the first time
            self.started = True
            os.makedirs(ROOMS, exist_ok=True)
            if self.outdated and not self.shown:                 # the same room again, as rooms are made now
                self.waiting = True
                self.button.setEnabled(False)
                self._make(self.outdated)
        if self.shown != self.opened:
            self._open()
        self._tell_play()

    def hideEvent(self, event):
        super().hideEvent(event)
        self.gamepad.off()
        self.view.rest(True)
        if self.making is None:
            self.stop()                         # gives the graphics card its memory back

    def _show(self, name):
        self.shown, self.light = name, None     # its light is its own too
        if self.isVisible():
            self._open()

    # ---- making rooms ------------------------------------------------------ #
    def shuffle(self):
        self.waiting = True
        self.button.setEnabled(False)
        if self.making and self.making == self.shown:       # its real light does not matter any more
            self.stop()
        if self.ahead:
            self._arrived()
        elif self.rough and self._fits(self.rough):
            self._early()
        elif self.making:                       # already on its way
            self.view.say("Finishing the next room")
        else:
            self._make()

    def _shape(self):
        """What the next room should be like: that is the end of its name. Any room can have any time of day."""
        values = self.rooms.values()
        return surroundings.timeless(surroundings.name(values["surroundings"], 0, values))

    def _fits(self, name):
        return self.wanted == re.sub(r"-\d+", "-0", surroundings.timeless(name), count=1)

    def _on_rooms(self):
        if self._shape() != self.wanted:        # else only the light is another, in the same room
            self.wanted = self._shape()
            if self.ahead and not self._fits(self.ahead):
                self.ahead = None
        self._tell_light()
        self.changed.emit()

    def _tell_light(self):
        values = self.rooms.values()
        hour, weather = values["time_of_day"], get(self.rooms.weather)
        wish = values["room_light"], values["odd_light"]
        if self.light != wish:                  # a new room, or another wish
            self.light = wish
            self.lamps = wish[0] or (random.choice(surroundings.LIGHTS[1:]) if random.uniform(0, 100) < wish[1] else surroundings.LIGHTS[0])
        if not weather and self.shown:
            chance = (surroundings.named(self.shown)[1] * 7919 + 13) % 100
            weather = next(one for most, one in WEATHERS if chance < most)
        self.view.light(hour, weather or "clear")
        self.view.lamps(self.lamps, not hour)

    def _make(self, again=None):
        """A random room, or `again` one that was there before."""
        command = room_maker.command()
        if self.maker is not None and command != self.command:        # a model changed
            self.stop()
        if self.maker is None:
            self.command = command
            maker = self.maker = QProcess(self)
            maker.setProcessChannelMode(QProcess.MergedChannels)
            maker.readyReadStandardOutput.connect(self._on_output)
            maker.finished.connect(self._on_ended)
            maker.errorOccurred.connect(self._on_error)
            self.buffer, self.log = b"", []
            room_maker.start(maker, command)
            if self.maker is None:              # it could not be started
                return
        self.rough = None
        self.making = again or self.wanted.replace("-0", f"-{random.randrange(1, 10 ** 6)}", 1)
        kind, seed, shape = surroundings.named(self.making)
        if self.waiting:
            self.view.say("Updating the room" if again else "Making a room")
        self.maker.write(json.dumps({
            "kind": kind, "seed": seed, **shape, "rough": True,
            "folder": os.path.join(ROOMS, self.making)}).encode() + b"\n")

    def _on_output(self):
        if self.maker is None:
            return
        self.buffer += bytes(self.maker.readAllStandardOutput())
        *lines, self.buffer = self.buffer.split(b"\n")
        for line in lines:
            if not line.startswith(b"@"):
                self.log = [*self.log[-30:], line.decode(errors="replace")]
                continue
            told = json.loads(line[1:])
            if "doing" in told and self.waiting:
                self.view.say(told["doing"])
            elif "rough" in told:               # it can be seen, its light gets better meanwhile
                self.rough = self.making
                if self.waiting:
                    self._early()
            elif "better" in told:              # the part one starts in has its real light
                if self.making == self.shown:
                    self.view.relit()
            elif "done" in told:
                name, self.making, self.rough = self.making, None, None
                if name == self.shown:
                    self.view.relit()
                    self._make() if self.isVisible() else self.stop()
                elif self._fits(name) or name == self.outdated:
                    self.ahead = name
                if self.waiting:
                    self._arrived() if self.ahead else self._make()
                elif not self.isVisible():
                    self.stop()
                self.changed.emit()
            elif "failed" in told:
                self.making = self.rough = None
                self._trouble(f"The room could not be made: {told['failed']}")

    def _early(self):
        """The room that is being made can be seen already: show it. The one after follows once this one is done."""
        if not self._fits(self.rough) and self.rough != self.outdated:
            return                              # another was asked for since
        self.waiting, self.outdated = False, None
        self._show(self.rough)
        self.button.setEnabled(True)
        self._tidy()
        self.changed.emit()

    def _arrived(self):
        """The next room is ready and wanted: show it and start on the one after."""
        name, self.ahead, self.waiting, self.outdated = self.ahead, None, False, None
        self._show(name)
        self.button.setEnabled(True)
        if self.making is None:
            self._make()
        self._tidy()
        self.changed.emit()

    def _tidy(self):
        keep = {self.shown, self.ahead, self.making, f"{self.making}.new"}
        for name in os.listdir(ROOMS):
            if ours(name) and name not in keep:
                shutil.rmtree(os.path.join(ROOMS, name), ignore_errors=True)

    def _trouble(self, text):
        print("\n".join(self.log), file=sys.stderr)
        if self.waiting:
            self.view.say(text, True)
        self.waiting = False
        self.button.setEnabled(True)

    def _on_ended(self, *_):
        self.maker.deleteLater()
        self.maker = self.making = self.rough = None
        self._trouble("The room maker stopped before the room was ready. Press Shuffle to try again.")

    def _on_error(self, error):
        if error == QProcess.FailedToStart:     # the only error without "finished"
            self.maker = self.making = self.rough = None
            self._trouble("The room maker could not be started.")

    def stop(self):
        maker, self.maker, self.making, self.rough = self.maker, None, None, None
        if maker is not None:
            maker.finished.disconnect(self._on_ended)
            maker.errorOccurred.disconnect(self._on_error)
            maker.kill()
            maker.waitForFinished(2000)
            maker.deleteLater()

    # ---- remembered between runs ------------------------------------------- #
    def persist(self):
        return {"rooms": self.rooms.persist(), "shown": self.shown or self.outdated, "ahead": self.ahead,
                "playing": self.view.playing, "inside": self.view.inside, "points": self.view.points, "dials": self.view.dials, "distances": self.view.distances,
                "standard": self.view.standard, "loud": self.view.loud,
                "invert": self.invert.isChecked(), "detail": self.detail.currentIndex()}

    def restore(self, saved):
        self.rooms.restore(saved.get("rooms"))
        self.wanted = self._shape()
        view = self.view
        view.play(bool(saved.get("playing")))
        view.set_inside(bool(saved.get("inside", True)))
        view.set_points(bool(saved.get("points", True)))
        dials = saved.get("dials") or {}
        if "speed" in dials:                    # from before strafing had its own
            dials = {"strafe": dials["speed"], **dials}
        view.set_dials({name: value for name, value in dials.items() if name != "distance"})
        view.distances = dict(saved.get("distances") or ({"crazyflie": float(dials["zoom"])} if "zoom" in dials else {}))      # else from when that was the only drone
        view.set_drone()
        view.set_standard(bool(saved.get("standard")))
        view.set_loud(max(0, min(100, int(saved.get("loud", 100)))))
        self.invert.setChecked(bool(saved.get("invert", True)))
        self.detail.setCurrentIndex(max(0, min(2, int(saved.get("detail", 2)))))
        last = saved.get("shown")
        self.shown = last if usable(last) else None
        self.outdated = last if ours(last) and not self.shown else None
        self.ahead = saved.get("ahead") if usable(saved.get("ahead")) and self._fits(saved["ahead"]) else None
