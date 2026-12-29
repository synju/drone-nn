"""The preview's nice picture: its room with soft light, made and drawn by our own engine (../flying, watching.h there).

A room takes some seconds to make (room_maker.py), so the plain picture stays
until it is ready. The last rooms are kept, to open at once the next time. Another time of day
needs no other room: the engine fades over to it.
"""

from __future__ import annotations

import ctypes
import json
import os
import shutil
import sys
import time

import numpy as np
from PySide6.QtCore import QObject, QProcess, Qt, QTimer, Signal

from drone_nn import dress, surroundings
from drone_nn import hardware as hw
from drone_nn.config import ROOT

from . import room_maker
from .room_view import FAILED, LIBRARY, READY, RoomView
from .shuffler_tab import ours, usable

ROOMS = os.path.join(ROOT, "nice_rooms")
KEPT = 3                                        # rooms, of about 250 MB each
REAL = ctypes.POINTER(ctypes.c_float)


class Watching(RoomView):
    """The room with the drones in it, where the network flies them."""

    KIND = "watching"

    def __init__(self, parent, state, points):
        super().__init__(parent)
        self.state, self.points = state, points
        self.pointed = None                     # the points the engine has
        self.setAttribute(Qt.WA_TransparentForMouseEvents)      # the picture takes mouse and keys
        self.setFocusPolicy(Qt.NoFocus)
        self.full = True                        # no frame round it: the picture has none

    def push(self):
        """Tells the engine where everything is now, just before it draws the next picture."""
        if not self.engine:
            return
        now = np.frombuffer(self.state(self._since()), np.float32)
        if len(now):
            self.lib.watching_now(self.flying, now.ctypes.data_as(REAL), len(now))
        points = self.points()
        if points is not self.pointed:
            self.pointed = points
            told = np.empty((0, 3), np.float32) if points is None else np.ascontiguousarray(points, np.float32)
            self.lib.watching_points(self.flying, told.ctypes.data_as(REAL), len(told), hw.MAP_CELL)

    def _since(self):
        """Seconds since the last time."""
        now = time.perf_counter()
        before, self.pushed = getattr(self, "pushed", now), now
        return now - before

    def _take(self):
        self.push()
        super()._take()

    def wear(self, head):
        if self._start():
            files = (LIBRARY / "heads" / f"{head}.glb", LIBRARY / "heads" / "far" / f"{head}.glb") if head else ("", "")
            self.lib.watching_wear(self.flying, *(str(one).encode() for one in files))

    def dye(self, colours):
        if self._start():
            for k, part in enumerate(hw.PARTS):
                colour = (ctypes.c_float * 3)(*dress.light(colours[part])) if part in colours else None
                self.lib.watching_dye(self.flying, k, colour)

    def say(self, text, still=False):
        """The picture says what goes on."""
        super().say("")

    def _arrange(self):
        self.hint.hide()
        super()._arrange()


class NiceView(QObject):
    shown = Signal(bool)                        # it covers the plain picture, or no longer
    told = Signal(str)                          # what it is doing, "" for nothing

    def __init__(self, picture, state, points):
        """state(seconds): where everything is now, as bytes; points(): of the 3D map, or None. See worker.py."""
        super().__init__(picture)
        self.picture, self.state, self.points = picture, state, points
        self.name = self.view = self.maker = None
        self.time = ""                          # of day, "" for the room's own
        self.head, self.colours = "", {}        # the droid's head on its drones, "" for none; see dress.py
        self.buffer, self.log = b"", []
        self.lost = -60.0                       # when the graphics card last dropped it
        self.ticks = QTimer(self, interval=15)  # until the first picture, and while nothing is drawn
        self.ticks.timeout.connect(lambda: self.view is not None and self.view.push())
        picture.seen.connect(self._on_seen)

    def want(self, name):
        """The room to show, by its name (see surroundings.py), or None for none."""
        if name is not None:
            self._turn(surroundings.named(name)[2]["condition"] or "")
            name = surroundings.timeless(name)
        if name == self.name:
            return
        self.name = name
        self._stop_maker()
        self._cover(False)
        self.told.emit("")
        if name is None:
            self._drop()
            return
        os.makedirs(ROOMS, exist_ok=True)
        if usable(name, ROOMS):
            self._open()
        else:
            self._make()

    def _turn(self, time_of_day):
        if time_of_day != self.time:
            self.time = time_of_day
            if self.view is not None:
                self.view.light(time_of_day, "clear")

    def wear(self, head):
        if head != self.head:
            self.head = head
            if self.view is not None:
                self.view.wear(head)

    def dye(self, colours):
        if colours != self.colours:
            self.colours = dict(colours)
            if self.view is not None:
                self.view.dye(self.colours)

    def close(self):
        self.want(None)

    # ---- the engine --------------------------------------------------------- #
    def _drop(self):
        """Gives the graphics card its memory back."""
        self.ticks.stop()
        if self.view is not None:
            self.view.close_engine()
            self.view.deleteLater()
            self.view = self.picture.page = None

    def _open(self):
        self.told.emit("Opening the nice view")
        os.utime(os.path.join(ROOMS, self.name))        # used now: the last to be thrown away
        self._tidy()
        if self.view is None:
            view = self.view = Watching(self.picture, self.state, self.points)
            view.told.connect(self._on_told)
            self.picture.page = view
            self._cover(False)
            view.show()                         # beside the picture, where it draws but is not seen
            view.lower()
            view.light(self.time, "clear")
            view.wear(self.head)
            view.dye(self.colours)
        self.view.open(os.path.join(ROOMS, self.name))
        if not self.view.engine:
            self.told.emit("The nice view needs the engine, which is not built yet")
            return
        self.ticks.start()

    def _on_told(self, what, words):
        if self.view is None or self.name is None or self.sender() is not self.view:
            return
        if what == READY:
            self.told.emit("")
            self._cover(True)
        elif what == FAILED:
            print("Nice view:", words, file=sys.stderr)
            self._cover(False)
            if "DEVICE_LOST" in words and time.monotonic() - self.lost > 20:
                self.lost = time.monotonic()    # the driver gave up on it: that happens when many draw at once
                self._drop()
                QTimer.singleShot(1000, lambda name=self.name: self.view is None and name == self.name and name and self._open())
                return
            self.told.emit(f"The nice view could not be drawn: {words}")

    def _on_seen(self, seen):
        if self.view is not None:
            self.view.rest(not seen)
            (self.ticks.start if seen else self.ticks.stop)()

    def _cover(self, on):
        self.picture.cover(on)
        self.shown.emit(on)

    # ---- making a room ---------------------------------------------------- #
    def _make(self):
        self.told.emit("Making the nice view of this room")
        maker = self.maker = QProcess(self)
        maker.setProcessChannelMode(QProcess.MergedChannels)
        maker.readyReadStandardOutput.connect(self._on_output)
        maker.finished.connect(self._on_ended)
        maker.errorOccurred.connect(self._on_error)
        self.buffer, self.log = b"", []
        room_maker.start(maker, room_maker.command())
        if self.maker is None:                  # it could not be started
            return
        kind, seed, shape = surroundings.named(self.name)
        maker.write(json.dumps({"kind": kind, "seed": seed, **shape,
                                "folder": os.path.join(ROOMS, self.name)}).encode() + b"\n")
        maker.closeWriteChannel()               # it ends after this one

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
            if "doing" in told:
                self.told.emit(f"Making the nice view of this room: {told['doing'].lower()}")
            elif "failed" in told:
                self.log.append(told["failed"])

    def _on_ended(self, *_):
        self._on_output()
        self.maker.deleteLater()
        self.maker = None
        if usable(self.name, ROOMS):
            self._open()
        else:
            print("\n".join(self.log), file=sys.stderr)
            self.told.emit("The nice view of this room could not be made")

    def _on_error(self, error):
        if error == QProcess.FailedToStart:     # the only error without "finished"
            self.maker = None
            self.told.emit("The room maker could not be started")

    def _stop_maker(self):
        maker, self.maker = self.maker, None
        if maker is not None:
            maker.finished.disconnect(self._on_ended)
            maker.errorOccurred.disconnect(self._on_error)
            maker.kill()
            maker.waitForFinished(2000)
            maker.deleteLater()

    def _tidy(self):
        rooms = sorted((name for name in os.listdir(ROOMS) if ours(name)),
                       key=lambda name: os.path.getmtime(os.path.join(ROOMS, name)))
        whole = [name for name in rooms if not name.endswith(".new")]
        for name in {*rooms} - {*whole[-KEPT:]}:
            shutil.rmtree(os.path.join(ROOMS, name), ignore_errors=True)
