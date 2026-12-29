"""The left side of the Trainer tab: the live picture, what it shows, and flying around it."""

from __future__ import annotations

import random
import time

from PySide6.QtCore import QEvent, QRectF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFontMetrics, QPainter, QPen
from PySide6.QtWidgets import (
    QAbstractButton, QCheckBox, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)

from drone_nn import drones, heads, surroundings
from drone_nn import hardware as hw
from preview.camera import FreeCamera
from preview.worker import MOST, Wishes

from .common import caption
from .fields import COLUMNS, ColourPick, choice, fold, get, grid, number, put
from .mouse_lock import MouseLock
from .nice_view import NiceView
from .over_picture import Battery, bold, card
from .preview_sound import PreviewSound
from .surroundings import Surroundings

OFF_TEXT, STARTING = "Preview is off", "Starting..."
LAMPS = {"Automatic": "auto", "On": "on", "Off": "off"}
SHOWS = {"Show all drones": "all", "Show best drone": "best", "Show latest drone": "latest"}
HINT = ("Hold the right mouse button to look around and fly: W A S D, Space or E up, Ctrl or Q "
        "down, Shift faster, wheel changes the speed. V: drone view. P: pause. S and Shift+S: sound louder and quieter. F: full screen.")
KEYS = {Qt.Key_W: (0, 1, 0), Qt.Key_S: (0, -1, 0), Qt.Key_D: (1, 0, 0), Qt.Key_A: (-1, 0, 0),
        Qt.Key_Space: (0, 0, 1), Qt.Key_E: (0, 0, 1),
        Qt.Key_Control: (0, 0, -1), Qt.Key_Q: (0, 0, -1), Qt.Key_Shift: (0, 0, 0)}


class Switch(QAbstractButton):
    """A sliding on/off switch."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setCheckable(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setFocusPolicy(Qt.TabFocus)
        self.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)

    def sizeHint(self):
        return QSize(42, 24)

    def paintEvent(self, _event):
        paint = QPainter(self)
        paint.setRenderHint(QPainter.Antialiasing)
        paint.setPen(QPen(QColor("#e6e6e6"), 1) if self.hasFocus() else Qt.NoPen)
        paint.setBrush(QColor("#2f7fe0" if self.isChecked() else "#4a4a54"))
        paint.drawRoundedRect(QRectF(0.5, 0.5, 41, 23), 11.5, 11.5)
        paint.setPen(Qt.NoPen)
        paint.setBrush(QColor("#ffffff"))
        paint.drawEllipse(QRectF(21 if self.isChecked() else 3, 3, 18, 18))


class Scores(QWidget):
    """A list of names with numbers, wide enough for long numbers, so nothing moves while they count."""

    LONGEST = "-888.8"

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.setFont(bold(self))
        self.pairs = []

    def show_pairs(self, pairs):
        size = QFontMetrics(self.font())
        names, values = zip(*pairs)
        wide = max(map(size.horizontalAdvance, names)) + 16 + max(map(size.horizontalAdvance, (self.LONGEST, *values)))
        self.row = size.height() + 4
        self.pairs = pairs
        self.setFixedSize(wide + 20, self.row * len(pairs) + 10)
        self.update()
        self.show()

    def paintEvent(self, _event):
        paint = card(self)
        for k, (name, value) in enumerate(self.pairs):
            row = QRectF(10, 5 + k * self.row, self.width() - 20, self.row)
            paint.drawText(row, Qt.AlignLeft | Qt.AlignVCenter, name)
            paint.drawText(row, Qt.AlignRight | Qt.AlignVCenter, value)


class Corner(QWidget):
    """The drone's own view, small, over the picture."""

    def __init__(self, parent):
        super().__init__(parent)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.image = None
        self.hide()

    def show_image(self, image):
        self.image = image if image and not image.isNull() else None
        self.setVisible(self.image is not None)
        self.update()

    def paintEvent(self, _event):
        paint = QPainter(self)
        paint.setRenderHint(QPainter.SmoothPixmapTransform)
        spot = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        paint.drawImage(spot, self.image)
        paint.setPen(QPen(QColor("#45454f"), 2))
        paint.drawRect(spot)


class Picture(QWidget):
    """The live picture, 10:7 beside the settings or over the whole screen."""

    resized = Signal()
    seen = Signal(bool)
    landed = Signal()
    key = Signal(str)                   # "V", "3", "P", "S", "Shift+S", "F" or "Escape"

    def __init__(self, camera, parent=None):
        super().__init__(parent)
        self.camera = camera
        self.image, self.text, self.free = None, OFF_TEXT, True
        self.small = Corner(self)
        self.page, self.covered = None, False   # the nice view, and whether it is on top
        self.full = self.flying = self.locked = False
        self.held, self.last, self.mouse = set(), None, None
        self.times = []
        self.setFocusPolicy(Qt.StrongFocus)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.setMinimumWidth(240)
        self.fps, self.doing, self.score = QLabel(self), QLabel(self), Scores(self)
        self.paused = QLabel("Paused", self)
        self.loud = QLabel(self)
        self.loud_time = QTimer(self)
        self.loud_time.setSingleShot(True)
        self.loud_time.timeout.connect(self.loud.hide)
        for label in (self.fps, self.doing, self.paused, self.loud):
            label.setStyleSheet("background:rgba(16,16,20,166); border-radius:6px; padding:4px 9px;"
                                "color:#fff; font-weight:700; font-size:12px;")
            label.setAttribute(Qt.WA_TransparentForMouseEvents)
            label.hide()
        self.score.hide()
        self.battery = Battery(self)
        self.battery.move(10, 10)
        self.score_due = 0.0

    def sizeHint(self):
        return QSize(320, 224)

    # ---- what it shows ------------------------------------------------------ #
    def show_image(self, image, small=None):
        self.image = image
        self.small.show_image(small)
        now = time.perf_counter()
        self.times = [t for t in self.times if now - t < 1.0] + [now]
        if len(self.times) > 1:
            rate = (len(self.times) - 1) / (now - self.times[0])
            self.fps.setText(f"{rate:.0f} FPS")
            self.fps.show()
            self._place_fps()
        self.update()

    def cover(self, on):
        """The nice view on top, or out of sight beside it."""
        self.covered = on
        self.times = []
        self.fps.hide()                         # the nice view counts its own
        self._place_page()

    def _place_page(self):
        if self.page is not None:
            self.page.setGeometry(0 if self.covered else -self.width() - 50, 0,
                                  self.width(), self.height())

    def show_score(self, now, last, left, charge, volts, far, caught, average, many, limited):
        """This flight's points so far, those of the last one, the average of training, how far it is from its
        target and how long the next spot was between the two lines in this flight.
        One drone also shows its battery and how long its flight can still last. Slow enough to read."""
        moment = time.perf_counter()
        if moment < self.score_due:
            return
        self.score_due = moment + 0.2
        pairs = [("Score now (all drones)" if many else "Score now", f"{now:.1f}"),
                 ("Last", "--" if last is None else f"{last:.1f}"),
                 ("Training average", average),
                 ("Distance to target", f"{100 * far:.0f} cm" if far < 1.0 else f"{far:.2f} m"),
                 ("Between lines", f"{caught:.1f} s")]
        if not many:
            pairs.append(("Time left" if limited else "Battery left",
                          f"{int(left) // 60}:{int(left) % 60:02d}"))
            self.battery.show_charge(charge, volts)
        else:
            self.battery.hide()
        self.score.show_pairs(pairs)
        self._place_doing()

    def show_text(self, text):
        self.image, self.text, self.times = None, text, []
        self.fps.hide()
        self.score.hide()
        self.battery.hide()
        self.small.hide()
        self.update()

    def show_loud(self, loud):
        self.loud.setText(f"Propellers {loud}%")
        self._place_paused()
        self.loud.show()
        self.loud_time.start(1500)

    def _place_paused(self):
        self.loud.adjustSize()
        self.loud.move((self.width() - self.loud.width()) // 2, 80)
        self.paused.adjustSize()
        self.paused.move((self.width() - self.paused.width()) // 2, 48)

    def show_doing(self, text):
        """What the nice view is doing, at the bottom right; "" for nothing."""
        self.doing.setText(text)
        self.doing.setVisible(bool(text))
        self._place_doing()

    def _place_doing(self):
        """The list at the bottom right, and above it what the nice view is doing."""
        self.score.move(self.width() - self.score.width() - 14, self.height() - self.score.height() - 14)
        self.doing.adjustSize()
        low = self.height() - 14 if self.score.isHidden() else self.score.y() - 8
        self.doing.move(self.width() - self.doing.width() - 14, low - self.doing.height())

    shape = 1.0                         # how much wider the drone's own picture is than high

    def set_shape(self, shape):
        self.shape = shape
        self._place_small()

    def _place_small(self):
        side = round(0.3 * min(self.width(), self.height()))
        self.small.setGeometry(14, self.height() - side - 14, round(side * self.shape), side)

    def _place_fps(self):
        self.fps.adjustSize()
        self.fps.move(self.width() - self.fps.width() - 10, 10)

    def pixels(self):
        """(width, height) of the picture to draw for it."""
        scale = self.devicePixelRatioF()
        scale *= min(1.0, MOST / max(self.width() * scale, 1.0))
        return max(16, round(self.width() * scale)), max(16, round(self.height() * scale))

    def paintEvent(self, _event):
        paint = QPainter(self)
        paint.setRenderHint(QPainter.SmoothPixmapTransform)
        paint.fillRect(self.rect(), QColor("#0c0c0e" if self.image else "#1c1c21"))
        if self.image is None:
            paint.setPen(QColor("#8a8a92"))
            paint.drawText(self.rect().adjusted(12, 12, -12, -12), Qt.AlignCenter | Qt.TextWordWrap,
                           self.text)
            return
        size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
        paint.drawImage(QRectF((self.width() - size.width()) / 2, (self.height() - size.height()) / 2,
                               size.width(), size.height()), self.image)

    def resizeEvent(self, event):
        if not self.full:
            tall = max(168, self.width() * 7 // 10)
            if self.height() != tall:
                self.setFixedHeight(tall)
        self._place_fps()
        self._place_paused()
        self._place_doing()
        self._place_page()
        self._place_small()
        self.resized.emit()
        super().resizeEvent(event)

    def showEvent(self, event):
        if self.mouse is None:                  # early, to hear which window the pointer is in
            self.mouse = MouseLock(self.camera.turn)
        self.seen.emit(True)
        super().showEvent(event)

    def hideEvent(self, event):
        self.land()
        self.seen.emit(False)
        super().hideEvent(event)

    def closeEvent(self, event):
        if self.full:                           # closing the full screen only leaves it
            event.ignore()
            self.key.emit("Escape")

    # ---- flying, only while the right button is held ------------------------- #
    def land(self):
        if not self.flying:
            return
        self.flying = False
        self.held.clear()
        self.camera.land()
        self.mouse.off()
        self.unsetCursor()
        self.landed.emit()

    def _wish(self):
        wish = [sum(KEYS[k][way] for k in self.held) for way in range(3)]
        self.camera.wish(*wish, Qt.Key_Shift in self.held)

    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton and self.free and self.image is not None:
            self.flying, self.last = True, event.globalPosition()
            self.locked = self.mouse.on()       # else the pointer moves on, and tells it here
            self.setCursor(Qt.BlankCursor)
            self.setFocus()

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.RightButton:
            self.land()

    def mouseMoveEvent(self, event):
        if self.flying and not self.locked:
            now = event.globalPosition()
            self.camera.turn(now.x() - self.last.x(), now.y() - self.last.y())
            self.last = now
            self.locked = self.mouse.on()       # as soon as it can be

    def wheelEvent(self, event):
        if not self.flying:
            event.ignore()                      # scrolls the page
            return
        way = event.angleDelta()
        self.camera.faster((way.y() or way.x()) / 120)
        event.accept()

    def enterEvent(self, event):
        self.setFocus(Qt.MouseFocusReason)      # so V and F work
        super().enterEvent(event)

    def focusOutEvent(self, event):
        self.land()
        super().focusOutEvent(event)

    def event(self, event):
        if event.type() == QEvent.ShortcutOverride and self.flying:
            event.accept()                      # Ctrl held is flying down
            return True
        return super().event(event)

    def keyPressEvent(self, event):
        key = event.key()
        if self.flying and key in KEYS:
            self.held.add(key)
            self._wish()
        elif event.isAutoRepeat():
            pass
        elif key == Qt.Key_V:
            self.key.emit("V")
        elif key == Qt.Key_3:
            self.key.emit("3")
        elif key == Qt.Key_P:
            self.key.emit("P")
        elif key == Qt.Key_S:
            self.key.emit("Shift+S" if event.modifiers() & Qt.ShiftModifier else "S")
        elif key == Qt.Key_F:
            self.key.emit("F")
        elif key == Qt.Key_Escape and self.full:
            self.key.emit("Escape")
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat() and event.key() in self.held:
            self.held.discard(event.key())
            self._wish()
        else:
            super().keyReleaseEvent(event)

    def focusNextPrevChild(self, forward):
        return False if self.flying else super().focusNextPrevChild(forward)


class PreviewPanel(QWidget):
    switched = Signal(bool)             # on or off
    restart = Signal()
    moved = Signal(object)              # (room, start)
    changed = Signal()                  # something to remember

    def __init__(self, parent=None):
        super().__init__(parent)
        self.wishes, self.camera = Wishes(), FreeCamera()
        self.place = random.randrange(10 ** 6), 0   # the room, and where in it the first stage starts
        self.trained, self.limited = True, False
        self.average = "--"                     # points per flight in training, as in its tile

        self.col = QVBoxLayout(self)
        self.col.setContentsMargins(0, 0, 0, 0)
        self.col.setSpacing(8)
        self.picture = Picture(self.camera)
        self.col.addWidget(self.picture)
        self.points = lambda: None              # of the first drone's 3D map; the same
        self.state = lambda seconds: b""        # where everything is; manager.py gives the real one
        self.nice = NiceView(self.picture, lambda seconds: self.state(seconds), lambda: self.points())
        self.heard = lambda: None               # what there is to hear, the same
        self.sound = PreviewSound(lambda: self.heard())

        self.switch = Switch()
        self.word = QLabel("Off")
        self.word.setFixedWidth(26)
        again = QPushButton("Restart")
        again.setCursor(Qt.PointingHandCursor)
        again.setToolTip("Every drone starts a new flight. "
                         "The room and your place in it stay.")
        self.pause = QPushButton("Pause")
        self.pause.setCheckable(True)
        self.pause.setEnabled(False)
        self.pause.setCursor(Qt.PointingHandCursor)
        self.pause.setToolTip("Everything stands still, and you can fly around it (P).")
        self.show_which = choice(SHOWS, self.wishes.show, tip=(
            "All drones: copies of the latest network in the same room, flying through each "
            "other. Each has its own colour."))
        self.targets = QCheckBox("Show targets")
        self.targets.setToolTip("The point each drone must fly to.")
        self.lines = QCheckBox("Show lines")
        self.lines.setToolTip("A line from each drone to its target.")
        self.center = QCheckBox("Show center lines")
        self.center.setToolTip("The two upright lines in the drone's own view. The network always sees them, "
                               "and earns points while the future target, the red dot, is between them.")
        self.points_on = QCheckBox("Show 3D points")
        self.points_on.setToolTip("What the drone's scanner found: the 3D map that the network gets, in the room and over the "
                                  "drone's own view. Orange is close to the drone, blue 6 m away or more (3).")
        self.points_on.setChecked(True)
        self.drone_view = QCheckBox("Drone view")
        self.mini = QCheckBox("Mini view")
        self.mini.setToolTip("In full screen (F), the drone's own view in the bottom left corner "
                             "while you fly around freely.")
        self.mini.setChecked(True)
        row = QHBoxLayout()
        row.setSpacing(8)
        for widget in (self.switch, self.word, again, self.pause, self.show_which):
            row.addWidget(widget)
        row.addStretch(1)
        self.col.addLayout(row)
        ticks = QHBoxLayout()
        ticks.setSpacing(18)
        ticks.addWidget(self.targets)
        ticks.addWidget(self.lines)
        ticks.addWidget(self.drone_view)
        ticks.addWidget(self.mini)
        ticks.addWidget(self.center)
        ticks.addStretch(1)
        self.col.addLayout(ticks)
        amounts = QHBoxLayout()             # a row of their own: the preview can't be narrower than its widest one
        amounts.setSpacing(18)
        self.target_size = number(2.5, 0.5, 20.0, 1, 0.5, " cm", "How wide a target is drawn. The spot after it is a "
                                  "bit smaller. Only for show: how close counts as reached stays the same.")
        sized = QHBoxLayout()
        sized.setSpacing(6)
        sized.addWidget(caption("Target size"))
        sized.addWidget(self.target_size)
        amounts.addWidget(self.points_on)
        amounts.addLayout(sized)
        self.loud = number(60, 0, 100, 0, 10, "%", "How loud the propellers are, as in the Play tab (S and Shift+S). "
                           "Bumps stay as loud. 0%: no sound at all.")
        sounds = QHBoxLayout()
        sounds.setSpacing(6)
        sounds.addWidget(caption("Sound"))
        sounds.addWidget(self.loud)
        amounts.addLayout(sounds)
        amounts.addStretch(1)
        self.col.addLayout(amounts)
        lamps = QHBoxLayout()
        lamps.setSpacing(18)
        self.lamps = {}
        for key, name in (("front_light", "Front light"), ("bottom_light", "Bottom light")):
            self.lamps[key] = choice(LAMPS, "auto", tip=(
                "The drone's own light. Automatic: it comes on in the dark, as in training. On and Off hold "
                "whatever the room is like. Only here, not in training."))
            one = QHBoxLayout()
            one.setSpacing(6)
            one.addWidget(caption(name))
            one.addWidget(self.lamps[key])
            lamps.addLayout(one)
        lamps.addStretch(1)
        self.col.addLayout(lamps)
        self.new_room = QPushButton("New room")
        self.new_room.setToolTip("Another random room. It stays until you ask for the next one.")
        self.new_start = QPushButton("New start")
        self.new_start.setToolTip("Another place to take off from in this room. It stays too.")
        places = QHBoxLayout()
        places.setSpacing(8)
        for button, slot in ((self.new_room, self._on_new_room), (self.new_start, self._on_new_start)):
            button.setCursor(Qt.PointingHandCursor)
            button.clicked.connect(slot)
            places.addWidget(button)
        self.nicely = QCheckBox("Nice view")
        self.nicely.setToolTip("Drawn as in the Play tab. A new room takes some "
                               "seconds; until then you see the plain view.")
        places.addSpacing(8)
        places.addWidget(self.nicely)
        self.same_next = QCheckBox("Same future point")
        self.same_next.setToolTip("First stage only: the future point, where the drone must face, is in the same place "
                                  "every flight. New start or New room moves it. Only here, not in training.")
        places.addSpacing(8)
        places.addWidget(self.same_next)
        self.head = choice({"None": "", **{name.capitalize(): name for name in heads.names()}}, "",
                           tip="A droid's head on top of the drone. Only for show: it weighs nothing "
                               "and the network does not know of it.")
        places.addStretch(1)
        self.col.addLayout(places)
        self.colours = {part: ColourPick(name, "With all drones shown, their propellers keep the colours "
                                         "that tell them apart." if part == "propellers" else
                                         "Only for show: the network does not know of it.")
                        for one in map(drones.named, drones.KEYS) for part, name in one.PARTS.items()}      # of any drone
        self.painted = {}                       # the colours of the other drones, by their keys
        self.age = caption("--")
        self.col.addWidget(self.age, 0, Qt.AlignLeft)
        hint = caption(HINT)
        hint.setWordWrap(True)
        self.col.addWidget(hint)
        look, self.look = fold("Head and colours", grid(
            [("Head", self.head), *((box.title, box) for box in self.colours.values())]), self.changed.emit)
        self._show_parts()
        self.training = {"surroundings": surroundings.KINDS[0], **surroundings.DEFAULTS}    # where the training flies
        self.same_place = QCheckBox("Same as training")
        self.same_place.setChecked(True)
        self.same_place.setToolTip("The rooms are like those in training. Off: choose here, only for this preview.")
        self.rooms = Surroundings()
        where = QWidget()
        inside = QVBoxLayout(where)
        inside.setContentsMargins(0, 0, 0, 0)
        inside.setSpacing(8)
        inside.addWidget(self.same_place)
        inside.addWidget(self.rooms)
        where, self.where = fold("Environment", where, self.changed.emit)
        self.col.addWidget(where)
        self.col.addWidget(look)
        self.col.addStretch(1)

        self.targets.setChecked(self.wishes.targets)
        self.lines.setChecked(self.wishes.lines)
        self.center.setChecked(self.wishes.center)
        self._apply()
        self.switch.toggled.connect(self._on_switch)
        again.clicked.connect(self._on_restart)
        self.show_which.currentIndexChanged.connect(self._on_change)
        self.targets.toggled.connect(self._on_change)
        self.lines.toggled.connect(self._on_change)
        self.center.toggled.connect(self._on_change)
        self.drone_view.toggled.connect(self._on_change)
        self.mini.toggled.connect(self._on_change)
        self.points_on.toggled.connect(self._on_change)
        self.target_size.valueChanged.connect(self._on_change)
        self.loud.valueChanged.connect(self._on_change)
        self.pause.toggled.connect(self._on_pause)
        self.nicely.toggled.connect(self._on_change)
        self.same_next.toggled.connect(self._on_change)
        for one in self.lamps.values():
            one.currentIndexChanged.connect(self._on_change)
        self.same_place.toggled.connect(self._on_change)
        self.rooms.changed.connect(self._on_change)
        self.head.currentIndexChanged.connect(self._on_change)
        for box in self.colours.values():
            box.changed.connect(self._on_change)
        self.nice.shown.connect(self._on_nice)
        self.nice.told.connect(self.picture.show_doing)
        self.picture.resized.connect(self._on_resized)
        self.picture.seen.connect(self._on_seen)
        self.picture.landed.connect(self.changed)
        self.picture.key.connect(self._on_key)

    # ---- the controls ------------------------------------------------------- #
    def _on_switch(self, on):
        self.word.setText("On" if on else "Off")
        self.picture.land()
        self.pause.setChecked(False)
        self.pause.setEnabled(on)
        self.picture.show_text(STARTING if on else OFF_TEXT)
        self.sound.hush()
        self.switched.emit(on)
        self._apply()

    def _on_pause(self, on):
        self.pause.setText("Resume" if on else "Pause")
        self.picture.paused.setVisible(on)
        self._apply()

    def _on_restart(self):
        if self.switch.isChecked():
            self.restart.emit()
        else:
            self.switch.setChecked(True)

    def _on_new_room(self):
        self._move(random.randrange(10 ** 6), 0)

    def _on_new_start(self):
        self._move(self.place[0], self.place[1] + 1)

    def _move(self, *place):
        self.place = place
        self._apply()                           # first: the nice view is of the old room
        self.moved.emit(place)
        self.switch.setChecked(True)            # to see it
        self.changed.emit()

    def _paint(self):
        return {part: get(self.colours[part]) for part in hw.PARTS}

    def _show_parts(self):
        """The colours of the parts that the chosen drone has, and what its camera is like."""
        cells = self.head.parentWidget().parentWidget().layout()
        fields = {part: box.parentWidget() for part, box in self.colours.items()}
        for cell in fields.values():
            cells.removeWidget(cell)
            cell.hide()
        for k, part in enumerate(hw.PARTS, 1):              # after the head
            cells.addWidget(fields[part], k // COLUMNS, k % COLUMNS)
            fields[part].show()
        self.drone_view.setToolTip(f"What the drone's own camera sees: {hw.VIEW}. Off: fly around freely.")
        self.points_on.setVisible(bool(hw.SCANS))          # only a drone with a scanner has any
        self.picture.set_shape(hw.EYE_SHAPE)

    def set_drone(self, before):
        """Another one was chosen. The preview is off meanwhile, and what draws or sounds is closed."""
        self.painted[before] = {part: get(self.colours[part]) for part in drones.named(before).PARTS}
        colours = self.painted.pop(drones.key(), {})
        for part in hw.PARTS:
            self.colours[part].set(colours.get(part, ""))
        self._show_parts()
        self._apply()

    def set_fixed_start(self, fixed):
        """Whether the stage starts from one place, so there is one to choose."""
        self.new_start.setVisible(fixed)
        self.same_next.setVisible(fixed)
        self.limited = fixed                    # that stage also keeps its time limit

    def set_training(self, env):
        """The training's settings, which hold here too unless others are chosen."""
        training = {key: env[key] for key in self.training}
        if training != self.training:
            self.training = training
            self._apply()

    def _apply(self):
        """Hand the controls to the preview."""
        wishes = self.wishes
        self.rooms.setVisible(not self.same_place.isChecked())
        wishes.rooms = self.training if self.same_place.isChecked() else self.rooms.values()
        wishes.show, wishes.targets = get(self.show_which), get(self.targets)
        wishes.lines, wishes.drone_view = get(self.lines), get(self.drone_view)
        wishes.center = get(self.center)
        wishes.points = get(self.points_on) and bool(hw.SCANS)
        self.points_on.setEnabled(wishes.show != "all")
        self.drone_view.setEnabled(wishes.show != "all")
        wishes.target_size, wishes.paused = get(self.target_size) / 100, self.pause.isChecked()
        self.target_size.setEnabled(wishes.targets)
        self.lines.setEnabled(wishes.targets and not wishes.through_lens)   # there are none then
        self.picture.free = not wishes.through_lens
        wishes.mini = get(self.mini) and self.picture.full and not wishes.through_lens
        if wishes.through_lens:
            self.picture.land()
        wishes.same_next = get(self.same_next)
        wishes.lamps = tuple({"on": True, "off": False}.get(get(one)) for one in self.lamps.values())
        wishes.head = get(self.head)
        self.nice.wear(wishes.head)
        wishes.colours = {part: get(box) for part, box in self.colours.items() if part in hw.PARTS and get(box)}
        self.nice.dye(wishes.colours)
        self.nice.want(surroundings.name(wishes.rooms["surroundings"], self.place[0], wishes.rooms)
                       if get(self.nicely) and self.switch.isChecked() else None)

    def _on_nice(self, shown):
        self.wishes.nice = shown

    def _on_change(self):
        self._apply()
        self.changed.emit()

    def _on_resized(self):
        self.wishes.size = self.picture.pixels()

    def _on_seen(self, seen):
        self.wishes.visible = seen
        self._on_resized()

    def _on_key(self, key):
        if key == "V":
            if self.drone_view.isEnabled():
                self.drone_view.toggle()
        elif key == "3":
            if self.points_on.isEnabled() and hw.SCANS:
                self.points_on.toggle()
        elif key == "P":
            if self.pause.isEnabled():
                self.pause.toggle()
        elif key in ("S", "Shift+S"):
            self.loud.setValue(self.loud.value() + (10 if key == "S" else -10))
            self.picture.show_loud(self.loud.value())
        elif key == "F" or self.picture.full:
            self._fill_screen(not self.picture.full)

    def leave_full(self):
        if self.picture.full:
            self._fill_screen(False)

    def _fill_screen(self, full):
        picture = self.picture
        picture.land()
        picture.full = full
        self._apply()
        if full:
            self.setMinimumHeight(self.height())        # the page stays as it is meanwhile
            screen = self.screen()
            picture.setMinimumHeight(0)
            picture.setMaximumHeight(16777215)
            picture.setParent(None)
            picture.setScreen(screen)
            picture.setWindowTitle("Drone NN preview")
            picture.showFullScreen()
        else:
            picture.setWindowState(Qt.WindowNoState)
            self.col.insertWidget(0, picture)
            picture.show()
            self.setMinimumHeight(0)
        picture.setFocus()

    # ---- from the preview ----------------------------------------------------- #
    def show_frame(self, image, small=None, scores=(0.0, None, 0.0, 1.0, 25.2, 0.0, 0.0)):
        if self.switch.isChecked():             # not one still on its way after switching off
            if self.wishes.nice:
                self.picture.small.show_image(small)
            elif not image.isNull():            # else one from just before the nice view went
                self.picture.show_image(image, small)
            self.picture.show_score(*scores, self.average, self.wishes.show == "all",
                                    self.limited)
            self.sound.play(self.loud.value())

    def show_status(self, text):
        self.picture.show_text(text)

    def set_trained(self, trained):
        self.trained = trained

    def set_age(self, text):
        name = "Best" if self.wishes.show == "best" else "Latest"
        if self.switch.isChecked() and not self.trained:
            self.age.setText(f"No {name.lower()} model yet: this network is untrained")
        else:
            self.age.setText(f"{name} model - {text}")

    # ---- remembered between runs --------------------------------------------- #
    def persist(self):
        return {"show": get(self.show_which), "targets": get(self.targets),
                "lines": get(self.lines), "center": get(self.center), "target_size": get(self.target_size), "loud": get(self.loud),
                "drone_view": get(self.drone_view), "points": get(self.points_on), "mini": get(self.mini),
                **{key: get(one) for key, one in self.lamps.items()},
                "nice": get(self.nicely), "same_next": get(self.same_next), "head": get(self.head),
                "colours": self._paint(), "other_colours": self.painted,
                "look_open": not self.look.isHidden(), "where_open": not self.where.isHidden(),
                "same_place": get(self.same_place), "rooms": self.rooms.persist(),
                "room": self.place[0], "start": self.place[1],
                "camera": self.camera.persist()}

    def restore(self, saved):
        """Everything but the switch: it is off when the app starts."""
        for key, widget in (("show", self.show_which), ("targets", self.targets),
                            ("lines", self.lines), ("center", self.center), ("target_size", self.target_size), ("loud", self.loud),
                            ("drone_view", self.drone_view), ("mini", self.mini), ("points", self.points_on), ("nice", self.nicely),
                            ("same_next", self.same_next), ("head", self.head), ("same_place", self.same_place), *self.lamps.items()):
            put(widget, saved.get(key))
        self.painted = dict(saved.get("other_colours") or {})
        for part, box in self.colours.items():
            put(box, (saved.get("colours") or {}).get(part))
        self.look.setVisible(bool(saved.get("look_open")))
        self.where.setVisible(bool(saved.get("where_open")))
        self.rooms.restore(saved.get("rooms"))
        if "room" in saved:
            self.place = int(saved["room"]), int(saved.get("start", 0))
        self.camera.restore(saved.get("camera") or {})
        self._apply()
