"""Flying the drone in a room: the view of the room (room_view.py) with the controls, the battery and
what to do next over it. The flying itself is in ../flying, see flying.h there.
"""

from __future__ import annotations

import ctypes
import time

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import QLabel

from drone_nn import drones
from drone_nn import hardware as hw

from .over_picture import Battery, Slider
from .room_view import HINTS, PICTURE, RoomView, hints

DIALS = ("speed", "strafe", "turning", "distance")  # in the order of flying.h
WAITS = "Getting the drone ready"


class RoomWithDrone(RoomView):
    changed = Signal()                          # something that is remembered

    def __init__(self, parent=None):
        super().__init__(parent)
        self.playing = False                    # flying the drone, not just looking around
        self.inside = True                      # through the drone's camera, not from behind
        self.points = True                      # show what its scanner finds
        self.standard = False                   # which controls
        self.invert = True
        self.loud = 100                         # the propellers, in percent
        self.dials = {"speed": 4.5, "strafe": 4.5, "turning": 125.0, "distance": hw.ZOOM}     # m/s, m/s, degrees/s: sliders; m
        self.distances = {}                     # the last of these, for each drone
        self.plugged = False                    # is there a controller?
        self.told_at, self.now = 0.0, None

        self.note = QLabel(self)
        self.note.setStyleSheet("background:rgba(28,28,33,217); border-radius:6px; color:#fff; font-size:13px; padding:8px 14px;")
        self.note.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.note.hide()
        self.battery = Battery(self)
        self.sliders = {"speed": Slider("Speed", "m/s", 0.5, 6, 0.1, self), "strafe": Slider("Strafe", "m/s", 0.5, 6, 0.1, self),
                        "turning": Slider("Turn", "\u00b0/s", 30, 360, 5, self)}
        for name, slider in self.sliders.items():
            slider.changed.connect(lambda name=name, slider=slider: self._on_slider(name, slider.value))
        self.set_dials(self.dials)

    # ---- what the tab asks ------------------------------------------------- #
    def _begin(self):
        super()._begin()                        # then all it does not know yet
        self._fly("standard", self.standard)
        self._fly("invert", self.invert)
        self._fly("loud", self.loud)
        self._fly("inside", self.inside)
        self._fly("points", self.points)
        for which, name in enumerate(DIALS):
            self._fly("dial", which, self.dials[name])
        self._fly("play", self.playing)

    def _fly(self, name, *given):
        if self.flying:
            getattr(self.lib, f"flying_{name}")(self.flying, *given)

    def play(self, on):
        self.playing, self.now = on, None
        self._fly("play", on)
        if not on and self.doing.text() == WAITS:
            self.say("")
        self._tell()

    def set_inside(self, on):
        self.inside = on
        self._fly("inside", on)
        self._tell()

    def set_points(self, on):
        self.points = on
        self._fly("points", on)
        self._tell()

    def set_standard(self, on):
        self.standard = on
        self._fly("standard", on)
        self._tell()

    def set_invert(self, on):
        self.invert = on
        self._fly("invert", on)

    def set_loud(self, much):
        self.loud = much
        self._fly("loud", much)
        self._tell()

    def set_dials(self, dials):
        for which, name in enumerate(DIALS):
            if name in dials:
                self.dials[name] = float(dials[name])
                self._fly("dial", which, self.dials[name])
                if name in self.sliders:
                    self.sliders[name].set_value(self.dials[name])

    def _far(self, metres):
        """How far behind the drone one is: each has its own."""
        self.dials["distance"] = self.distances[drones.key()] = metres

    def set_drone(self):
        """Another was chosen: the engine is closed, and begins anew with that one."""
        self.dials["distance"] = self.distances.get(drones.key(), hw.ZOOM)
        self.now = None
        self.battery.hide()

    def power(self):
        self._fly("power")

    def pad(self, state):
        """The controller as it is now (see flying.h), None: there is none."""
        self._fly("pad", (ctypes.c_float * 14)(*state) if state else None)
        if self.plugged != bool(state):
            self.plugged = bool(state)
            self._tell()

    # ---- what lies over the picture ------------------------------------------ #
    def _on_slider(self, name, value):
        self.set_dials({name: value})
        self.changed.emit()

    def _on_told(self, what, words):
        super()._on_told(what, words)
        if what == PICTURE and self.playing and time.monotonic() - self.told_at < 0.1:      # slow enough to read
            return
        self._tell()

    def _controls(self):
        behind = not self.inside
        if self.standard:
            sticks = (("Left stick", "up, down, turn"), ("Right stick", "fly"), ("Right trigger", "faster"), ("Left trigger", "slower"))
        else:
            sticks = (("Left stick", "fly"), ("Right stick", "turn, " + ("camera up, down" if behind else "up, down")), ("Right trigger", "up"), ("Left trigger", "down"))
        return (*sticks, ("LB / RB", "zoom" if behind else "turn"), ("A", "extra acceleration"), ("Press left / right stick", "front, bottom light"),
                ("Start / Enter", "on, off"), ("B", "back to the start"), ("C", "simple controls" if self.standard else "standard controls"),
                ("S / Shift S", f"propellers {self.loud}%"), ("V / Back", "from behind" if self.inside else "drone camera"),
                *((("3", "hide 3D points" if self.points else "show 3D points"),) if hw.SCANS else ()), ("M", "look around"), ("F", "full screen"))

    def _advice(self):
        now, behind, key = self.now, not self.inside, "<b style='color:#f59e0b'>{}</b>".format
        if now.charge <= 0:
            return f"The battery is empty. {key('B')} puts in a full one"
        if now.crashed:
            return f"The motors cut out. {key('Start')} or {key('Enter')} switches them on again" if now.upright else f"The motors cut out. {key('B')} puts the drone back"
        lifts = [key("Left stick up")] if self.standard else [key("Right trigger")] if behind else [key("Right trigger"), key("right stick up")]
        if not now.on:
            also = "" if self.standard else ", ".join(lifts) + ", "
            around = f". The {key('sticks')} look around it, {key('LB')} and {key('RB')} zoom" if behind else ""
            return f"The drone is off. {also}{key('Start')} or {key('Enter')} switches it on{around}"
        return f"{' or '.join(lifts)} to take off" if now.landed and not now.flown else ""

    def _tell(self):
        """Everything over the picture, as it is now."""
        self.told_at = time.monotonic()
        if self.ready and self.engine and self.playing:
            self.now = self._state()
        there = self.now is not None and self.playing and self.now.there
        if there and abs(self.now.zoom - self.dials["distance"]) > 1e-3:        # with the bumpers
            self._far(self.now.zoom)
            self.changed.emit()
        if self.ready and self.playing and not there and not self.doing.text():
            self.say(WAITS)
        elif there and self.doing.text() == WAITS:
            self.say("")
        words = hints(HINTS) if not self.playing else ("" if self.plugged else "<span style='color:#f59e0b'>Connect&nbsp;the&nbsp;Xbox&nbsp;controller</span>&nbsp;&nbsp; ") + hints(self._controls())
        text = self._advice() if there else ""
        if words != self.hint.text() or text != self.note.text():
            self.hint.setText(words)
            self.note.setText(text)
            self._arrange()
        self.note.setVisible(bool(text))
        if there:
            self.battery.show_charge(self.now.charge, self.now.volts)
        else:
            self.battery.hide()
        for slider in self.sliders.values():
            slider.setVisible(there)

    def _state(self):
        now = self.lib.flying_state()
        self.lib.flying_now(self.flying, ctypes.byref(now))
        return now

    def set_full(self, on):
        super().set_full(on)
        self._arrange()

    def _arrange(self):
        super()._arrange()
        wide, high = self.width(), self.height()
        self.note.adjustSize()
        self.note.move((wide - self.note.width()) // 2, round(high * 0.14))
        self.battery.move(14 + (round(wide / 2 - min(wide, high * hw.EYE_SHAPE) / 2) if self.inside else 0), 14)       # in the corner of what its camera sees
        right = wide - 10
        for slider in reversed(self.sliders.values()):
            slider.fit(high)
            right -= slider.width()
            slider.move(right, (high - slider.height()) // 2)
            right -= 6
