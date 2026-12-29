"""Looking around in a room, drawn by our own engine (~/Projects/engine, embed/engine_view.h there).

It draws on a thread of its own and hands over finished pictures; this shows them. It is built together
with the flying (../flying, see flying_view.py): cmake -B build -G Ninja && cmake --build build
"""

from __future__ import annotations

import ctypes
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QApplication, QHBoxLayout, QLabel, QWidget

from .mouse_lock import MouseLock
from drone_nn import drones
from drone_nn.config import ROOT

LIBRARY = Path.home() / "Projects" / "asset-library"
BUILT = Path(ROOT) / "flying" / "build" / "libflying.so"
PICTURE, READY, FAILED = range(3)               # what it tells
AHEAD, BACK, LEFT, RIGHT, UP, DOWN, FAST = (1 << k for k in range(7))
# By where they are on the keyboard (Linux), so another layout flies the same; and by name where that is not told.
PLACES = {25: AHEAD, 39: BACK, 38: LEFT, 40: RIGHT, 26: UP, 65: UP, 24: DOWN, 37: DOWN, 105: DOWN, 50: FAST, 62: FAST}
NAMES = {Qt.Key_W: AHEAD, Qt.Key_S: BACK, Qt.Key_A: LEFT, Qt.Key_D: RIGHT, Qt.Key_E: UP, Qt.Key_Space: UP,
         Qt.Key_Q: DOWN, Qt.Key_Control: DOWN, Qt.Key_Shift: FAST}
AROUND, BEHIND = QColor("#1f1f24"), QColor("#16161a")      # of the app, and where there is no picture
ROUND = 8
OPENING = "Opening the room"

HINTS = (("M", "fly the drone"), ("Hold right click", "look around"), ("W A S D", "fly"), ("Space / E", "up"),
         ("Ctrl / Q", "down"), ("Shift", "faster"), ("Scroll", "speed"), ("F", "full screen"))

_TOLD = ctypes.CFUNCTYPE(None, ctypes.c_int, ctypes.c_char_p)


class FlyingState(ctypes.Structure):            # flying_state in flying.h
    _fields_ = [*((name, ctypes.c_int) for name in ("there", "on", "crashed", "landed", "flown", "upright")),
                *((name, ctypes.c_float) for name in ("charge", "volts", "zoom")), ("at", ctypes.c_float * 3), ("heading", ctypes.c_float)]


def hints(pairs):
    """Keys and what they do, in one line that breaks only between them."""
    return "&nbsp;&nbsp; ".join(f"<b style='color:#fff'>{key.replace(' ', '&nbsp;')}</b>&nbsp;{does.replace(' ', '&nbsp;')}" for key, does in pairs)


def library():
    """Throws OSError if the engine has not been built."""
    lib = ctypes.CDLL(str(BUILT))
    view, text, number, real = ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int, ctypes.c_float
    for name, given in {"open": [text, text], "light": [text, text], "lamps": [text, number], "size": [number, number],
                        "rest": [number], "relit": [], "detail": [number], "figures": [ctypes.POINTER(real), ctypes.POINTER(number)], "input": [number, number, real, real, real]}.items():
        call = getattr(lib, f"engine_view_{name}")
        call.argtypes, call.restype = [view, *given], None
    for name, given in {"end": [], "play": [number], "inside": [number], "points": [number], "standard": [number], "invert": [number], "loud": [number],
                        "dial": [number, real], "pad": [ctypes.POINTER(real)], "power": [], "now": [ctypes.POINTER(FlyingState)]}.items():
        call = getattr(lib, f"flying_{name}")
        call.argtypes, call.restype = [view, *given], None
    for name, given in {"end": [], "now": [ctypes.POINTER(real), number], "dye": [number, ctypes.POINTER(real)], "wear": [text, text]}.items():
        call = getattr(lib, f"watching_{name}")
        call.argtypes, call.restype = [view, *given], None
    for name, given in {"end": [], "now": [ctypes.POINTER(real), number, real], "quiet": []}.items():
        call = getattr(lib, f"hearing_{name}")
        call.argtypes, call.restype = [view, *given], None
    lib.watching_points.argtypes, lib.watching_points.restype = [view, ctypes.POINTER(real), number, real], None
    lib.watching_start.argtypes, lib.watching_start.restype = [_TOLD, text], view
    lib.watching_view.argtypes, lib.watching_view.restype = [view], view
    lib.hearing_start.argtypes, lib.hearing_start.restype = [text], view
    lib.flying_state = FlyingState
    lib.flying_start.argtypes, lib.flying_start.restype = [_TOLD, text], view
    lib.flying_view.argtypes, lib.flying_view.restype = [view], view
    lib.engine_view_picture.argtypes = [view, ctypes.POINTER(ctypes.c_void_p), *[ctypes.POINTER(number)] * 3]
    lib.engine_view_picture.restype = number
    return lib


class Spinner(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(20, 20)
        self.timer = QTimer(self, interval=16)
        self.timer.timeout.connect(self.update)

    def showEvent(self, _event):
        self.timer.start()

    def hideEvent(self, _event):
        self.timer.stop()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        ring = QRectF(2, 2, 16, 16)
        p.setPen(QPen(QColor("#3a3a3a"), 3))
        p.drawEllipse(ring)
        p.setPen(QPen(QColor("#f59e0b"), 3, Qt.SolidLine, Qt.FlatCap))
        p.drawArc(ring, int((135 - time.monotonic() / 0.8 % 1 * 360) * 16), -90 * 16)


class RoomView(QWidget):
    told = Signal(int, str)                     # from the engine's thread
    KIND = "flying"                             # which of the views in the library

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMinimumSize(1, 1)
        self.flying = self.engine = self.lib = None        # the engine is a part of the flying
        self.ready = False                      # is there a room?
        self.image = None                       # the newest picture; its dots belong to the engine
        self.full = False
        self.looking, self.keys, self.at = False, 0, QPointF()
        self.mouse, self.held = None, False
        self.shown_at = deque()                 # when the last pictures came, while moving
        self.detail = 2
        self.told.connect(self._on_told)
        self._tell_app = _TOLD(lambda what, words: self.told.emit(what, words.decode(errors="replace")))     # kept, or it would be thrown away while in use

        dark = "background:rgba(28,28,33,217); border-radius:6px; color:#c6c6cd; font-size:12px;"
        self.hint = QLabel(hints(HINTS), self)
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet(dark + "padding:6px 10px;")
        self.fps = QLabel(self)                 # and how long the graphics card takes for a picture, and how much of its memory is in use
        self.fps.setStyleSheet("background:rgba(16,16,20,166); border-radius:6px; color:#fff; font-size:12px; font-weight:700; padding:4px 9px;")
        self.busy = QWidget(self)
        self.busy.setObjectName("busy")
        self.busy.setAttribute(Qt.WA_StyledBackground)
        row = QHBoxLayout(self.busy)
        row.setContentsMargins(10, 6, 10, 6)
        row.setSpacing(10)
        self.spinner, self.doing = Spinner(), QLabel()
        self.doing.setStyleSheet("color:#c6c6cd; font-size:13px;")
        row.addWidget(self.spinner)
        row.addWidget(self.doing)
        for one in (self.hint, self.fps, self.busy):
            one.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.hint.hide()
        self.fps.hide()
        QApplication.instance().aboutToQuit.connect(self.close_engine)

    # ---- what the tab asks ------------------------------------------------- #
    def _start(self) -> bool:
        if self.engine is None:
            try:
                self.lib = library()
            except OSError as problem:
                self.say(f"The engine is not built yet: {problem}", True)
                return False
            self.flying = getattr(self.lib, f"{self.KIND}_start")(self._tell_app, drones.told())       # the chosen drone
            self.engine = getattr(self.lib, f"{self.KIND}_view")(self.flying)
            self._begin()
        return True

    def _begin(self):
        self.lit = self.lamp = None
        self.lib.engine_view_detail(self.engine, self.detail)
        self._tell_size()

    def open(self, folder):
        """Say how light it is first: then it opens like that."""
        if self._start():
            self.say(OPENING)
            self.lib.engine_view_open(self.engine, str(folder).encode(), str(LIBRARY / "textures").encode())

    def relit(self):
        """The open room has its real light now: it fades to that."""
        if self.engine:
            self.lib.engine_view_relit(self.engine)

    def light(self, time_of_day, weather):
        if self._start() and self.lit != (time_of_day, weather):
            self.lit = time_of_day, weather
            self.lib.engine_view_light(self.engine, time_of_day.encode(), weather.encode())

    def lamps(self, kind, evening):
        if self._start() and self.lamp != (kind, evening):
            self.lamp = kind, evening
            self.lib.engine_view_lamps(self.engine, kind.encode(), evening)

    def set_detail(self, detail):
        """0 low, 1 medium, 2 high. An open room is loaded again."""
        self.detail = detail
        if self.engine:
            self.lib.engine_view_detail(self.engine, detail)

    def rest(self, on):
        if self.engine:
            self.lib.engine_view_rest(self.engine, on)

    def say(self, text, still=False):
        """Words next to a turning ring; "" for none. still: just words."""
        self.doing.setText(text)
        self.spinner.setVisible(not still)
        self.busy.setStyleSheet("" if self.image is None else "#busy { background:rgba(28,28,33,217); border-radius:6px; }")
        self.busy.setVisible(bool(text))
        self._arrange()

    def set_full(self, on):
        self.full = on
        self.update()

    def close_engine(self):
        flying, self.flying, self.engine, self.image, self.ready = self.flying, None, None, None, False
        if flying:
            getattr(self.lib, f"{self.KIND}_end")(flying)

    # ---- what the engine tells --------------------------------------------- #
    def _on_told(self, what, words):
        if not self.engine:
            return
        if what == PICTURE:
            self.update()
        elif what == READY:
            self.ready = True
            self.hint.show()
            if self.doing.text() == OPENING:    # else it says what goes on after that
                self.say("")
        elif what == FAILED:
            self.say(f"The room could not be drawn: {words}", True)

    def _take(self):
        """The newest picture. Asking for it lets the engine draw the next."""
        if not self.engine:
            return
        dots, wide, high, moving = ctypes.c_void_p(), ctypes.c_int(), ctypes.c_int(), ctypes.c_int()
        if self.lib.engine_view_picture(self.engine, ctypes.byref(dots), ctypes.byref(wide), ctypes.byref(high), ctypes.byref(moving)) < 2:
            return                              # none, or still the same
        size = wide.value * high.value * 4
        # In the window's own order of colours: any other would be converted, dot by dot.
        self.image = QImage((ctypes.c_uint8 * size).from_address(dots.value), wide.value, high.value, wide.value * 4, QImage.Format_RGB32)
        if moving.value:
            self._count(time.monotonic())

    def _count(self, now):
        came = self.shown_at
        if came and now - came[-1] > 0.25:
            came.clear()
        came.append(now)
        while now - came[0] > 1:
            came.popleft()
        if len(came) > 8:
            took, memory = ctypes.c_float(), ctypes.c_int()
            self.lib.engine_view_figures(self.engine, ctypes.byref(took), ctypes.byref(memory))
            text = f"{round((len(came) - 1) / (now - came[0]))} FPS, {took.value:.0f} ms, {memory.value / 1024:.1f} GB"
            if text != self.fps.text():
                self.fps.setText(text)
                self.fps.show()
                QTimer.singleShot(0, self._arrange)

    def paintEvent(self, _event):
        self._take()
        p = QPainter(self)
        whole = QRectF(self.rect())
        if self.image is None:
            p.fillRect(whole, BEHIND)
        else:
            dpr = self.devicePixelRatioF()
            size = self.image.size() / dpr
            if abs(size.width() - self.width()) > 1 or abs(size.height() - self.height()) > 1:
                p.setRenderHint(QPainter.SmoothPixmapTransform)         # drawn less sharply, or for another size
                p.drawImage(whole, self.image)
            else:                               # dot for dot
                p.save()
                p.scale(1 / dpr, 1 / dpr)       # so Qt sees that nothing has to be scaled, and only copies it
                p.drawImage(0, 0, self.image)
                p.restore()
        if not self.full:
            p.setRenderHint(QPainter.Antialiasing)
            corners = QPainterPath()
            corners.addRect(whole)
            corners.addRoundedRect(whole, ROUND, ROUND)
            p.fillPath(corners, AROUND)
            p.setPen(QColor("#45454f"))
            p.drawRoundedRect(whole.adjusted(0.5, 0.5, -0.5, -0.5), ROUND, ROUND)

    # ---- sizes --------------------------------------------------------------- #
    def resizeEvent(self, _event):
        self._tell_size()
        self._arrange()

    def _tell_size(self):
        if self.engine:
            dpr = self.devicePixelRatioF()
            self.lib.engine_view_size(self.engine, max(round(self.width() * dpr), 2), max(round(self.height() * dpr), 2))

    def _arrange(self):
        wide, high = self.width(), self.height()
        most = max(wide - 40, 60)
        self.hint.setWordWrap(False)
        one_line = self.hint.sizeHint().width()
        self.hint.setWordWrap(True)
        across = min(one_line, most)
        tall = self.hint.heightForWidth(across)
        self.hint.setGeometry(10, high - tall - 10, across, tall)
        self.fps.adjustSize()
        self.fps.move(wide - self.fps.width() - 10, 10)
        self.busy.adjustSize()
        if self.image is None:
            self.busy.move((wide - self.busy.width()) // 2, (high - self.busy.height()) // 2)
        else:
            beside = across + self.busy.width() + 30 <= wide or self.hint.isHidden()        # of the hints, else above them
            self.busy.move(wide - self.busy.width() - 10, high - self.busy.height() - (10 if beside else tall + 20))

    # ---- mouse and keys, while the right button is held ------------------------ #
    def _send(self, right=0.0, down=0.0, wheel=0.0):
        if self.engine:
            self.lib.engine_view_input(self.engine, self.looking, self.keys, right, down, wheel)

    def _land(self):
        if self.looking:
            self.looking, self.keys = False, 0
            if self.mouse:
                self.mouse.off()
            self.unsetCursor()
            self._send()

    def mousePressEvent(self, event):
        self.setFocus()
        if event.button() != Qt.RightButton:
            return
        if self.mouse is None:
            self.mouse = MouseLock(self._send)
        self.held = self.mouse.on()             # else the pointer moves on, and tells it itself
        self.looking, self.at = True, event.globalPosition()
        self.setCursor(Qt.BlankCursor)
        self._send()

    def mouseMoveEvent(self, event):
        if self.looking and not self.held:
            off, self.at = event.globalPosition() - self.at, event.globalPosition()
            self._send(off.x(), off.y())

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.RightButton:
            self._land()

    def wheelEvent(self, event):
        if self.looking:                        # with some keys it counts as sideways
            turned = event.angleDelta()
            self._send(wheel=(turned.y() or turned.x()) / 120)
        event.accept()

    def focusOutEvent(self, _event):
        self._land()

    def hideEvent(self, _event):
        self._land()

    @staticmethod
    def _key(event):
        return PLACES.get(event.nativeScanCode()) or NAMES.get(event.key(), 0)

    def event(self, event):
        if event.type() == QEvent.ShortcutOverride and self.looking and self._key(event):
            event.accept()                      # flying, not a shortcut of the app
            return True
        return super().event(event)

    def keyPressEvent(self, event):
        key = self._key(event)
        if not self.looking or not key:
            super().keyPressEvent(event)
        elif not event.isAutoRepeat():
            self.keys |= key
            self._send()

    def keyReleaseEvent(self, event):
        key = self._key(event)
        if not key:
            super().keyReleaseEvent(event)
        elif not event.isAutoRepeat() and self.keys & key:
            self.keys &= ~key
            self._send()
