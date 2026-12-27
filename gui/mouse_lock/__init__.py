"""Endless mouse-look: while on, the pointer stays put and only its movement is reported.

Works on Wayland desktops through lock.so (made by ./build). Elsewhere `on` returns False
and the pointer simply moves.
"""

from __future__ import annotations

import ctypes
import sys
from pathlib import Path

from PySide6.QtGui import QGuiApplication, QNativeInterface

_REPORT = ctypes.CFUNCTYPE(None, ctypes.c_double, ctypes.c_double)


_using = None                   # whoever holds the pointer now
_lock = None                    # (library, display), once made; False when it cannot be


def _moved(right, down):
    if _using:
        _using(right, down)


_report = _REPORT(_moved)       # kept, or it would be thrown away while in use


def _make():
    app = QGuiApplication.instance()
    if not QGuiApplication.platformName().startswith("wayland"):
        return False
    try:
        native = app.nativeInterface()
        if not isinstance(native, QNativeInterface.QWaylandApplication):
            return False
        lib = ctypes.CDLL(str(Path(__file__).with_name("lock.so")))
        lib.mouse_lock_start.argtypes = [ctypes.c_void_p, ctypes.c_void_p, _REPORT]
        lib.mouse_lock_on.argtypes = lib.mouse_lock_off.argtypes = [ctypes.c_void_p]
        lib.mouse_lock_off.restype = None
        display, seat = int(native.display()), int(native.seat())
        if lib.mouse_lock_start(display, seat, _report):
            return lib, display
    except (OSError, AttributeError, TypeError, ctypes.ArgumentError) as problem:
        print(f"The mouse cannot be held in place: {problem}", file=sys.stderr)
    return False


class MouseLock:
    """One per view; they share the lock, as only one can hold the pointer."""

    def __init__(self, moved):
        """moved(right, down) is called for every movement while the lock is on."""
        global _lock
        self.moved = moved
        if _lock is None:
            _lock = _make()

    def on(self) -> bool:
        global _using
        if not _lock:
            return False
        _using = self.moved
        return bool(_lock[0].mouse_lock_on(_lock[1]))

    def off(self):
        global _using
        if _lock and _using == self.moved:
            _using = None
            _lock[0].mouse_lock_off(_lock[1])
