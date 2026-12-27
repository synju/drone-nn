"""Reads the Xbox controller, straight from Linux: the browser inside Qt would only see it
after a button is pressed, and only while it has the focus."""

from __future__ import annotations

import array
import fcntl
import glob
import os
import struct

from PySide6.QtCore import QObject, QSocketNotifier, QTimer

EVENT = struct.Struct("<IhBB")              # time, value, kind, number (linux/joystick.h)
BUTTON, AXIS, FIRST = 1, 2, 0x80            # FIRST: how it already was when opened
READ_NAME = 0x80806A13                      # JSIOCGNAME(128)
STICKS = 6                                  # left x, y, left trigger, right x, y, right trigger
BUTTONS = {4: 6, 5: 7, 1: 8, 7: 9, 6: 10, 0: 11, 9: 12, 10: 13}    # both bumpers, B, Start, Back, A, both sticks pressed: where they go in the state

BACK = 10


def name_of(handle) -> str:
    name = array.array("B", bytes(128))
    fcntl.ioctl(handle, READ_NAME, name)
    return bytes(name).split(b"\0")[0].decode(errors="replace")


class Gamepad(QObject):
    """Calls ``changed`` with the state (see pad() in play.js), or None when there is no
    controller. It may be plugged in and out at any time."""

    def __init__(self, changed, parent=None):
        super().__init__(parent)
        self.changed = changed
        self.handle = self.notifier = None
        self.state = []
        self.seek = QTimer(self, interval=1000)
        self.seek.timeout.connect(self._find)

    def on(self):
        if self.handle is None:
            self._find()
            if self.handle is None:
                self.changed(None)
                self.seek.start()

    def off(self):
        self.seek.stop()
        self._close()

    def _find(self):
        for path in sorted(glob.glob("/dev/input/js*")):
            try:
                handle = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                continue
            try:
                name = name_of(handle).lower()
            except OSError:
                name = ""
            if not any(word in name for word in ("x-box", "xbox")):
                os.close(handle)
                continue
            self.seek.stop()
            self.handle = handle
            self.state = [0.0, 0.0, -1.0, 0.0, 0.0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0]
            self.notifier = QSocketNotifier(handle, QSocketNotifier.Read, self)
            self.notifier.activated.connect(self._read)
            self.changed(self.state)
            return

    def _read(self, *_):
        try:
            data = os.read(self.handle, EVENT.size * 64)
        except BlockingIOError:
            return
        except OSError:                     # pulled out
            data = b""
        if not data:
            self._close()
            self.changed(None)
            self.seek.start()
            return
        for _, value, kind, number in EVENT.iter_unpack(data):
            kind &= ~FIRST
            if kind == AXIS and number < STICKS:
                self.state[number] = round(value / 32767, 4)
            elif kind == BUTTON and number in BUTTONS:
                self.state[BUTTONS[number]] = value
        self.changed(self.state)

    def _close(self):
        if self.handle is not None:
            self.notifier.setEnabled(False)
            self.notifier.deleteLater()
            os.close(self.handle)
            self.handle = self.notifier = None
