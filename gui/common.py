"""Shared widgets and the dark theme, copied from xmen-nn's gui/common.py so both
apps look the same."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

from PySide6.QtCore import QEvent, QObject, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPalette
from PySide6.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QFrame, QHBoxLayout, QLabel,
    QPushButton, QSpinBox, QSplitter, QSplitterHandle, QVBoxLayout,
    QWidget,
)

from drone_nn.config import config_dir

_SUBTLE = "#8a8a92"


# --------------------------------------------------------------------------- #
# Settings persistence (~/.config/drone-nn/gui.json).
# --------------------------------------------------------------------------- #
def settings_path() -> Path:
    return Path(config_dir()) / "gui.json"


def load_settings() -> dict:
    try:
        with open(settings_path()) as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save_settings(data: dict) -> None:
    try:
        path = settings_path()
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".tmp")
        with open(tmp, "w") as f:
            json.dump(data, f)
        os.replace(tmp, path)
    except OSError:
        pass


# --------------------------------------------------------------------------- #
# No-wheel input widgets (scrolling over them scrolls the page, not the value).
# --------------------------------------------------------------------------- #
class NoWheelSpinBox(QSpinBox):
    def wheelEvent(self, ev):
        ev.ignore()


class NoWheelDoubleSpinBox(QDoubleSpinBox):
    def wheelEvent(self, ev):
        ev.ignore()


class NoWheelComboBox(QComboBox):
    def wheelEvent(self, ev):
        ev.ignore()


# --------------------------------------------------------------------------- #
# Section title + tab bar + caption.
# --------------------------------------------------------------------------- #
class ClickableTitle(QLabel):
    """A section title that folds its section when clicked (no arrow icon)."""

    clicked = Signal()

    def __init__(self, text, parent=None):
        super().__init__(text, parent)
        self.setObjectName("foldtitle")
        self.setCursor(Qt.PointingHandCursor)
        self.setAttribute(Qt.WA_Hover, True)

    def mousePressEvent(self, ev):
        if ev.button() == Qt.LeftButton:
            self.clicked.emit()
        super().mousePressEvent(ev)


class TabBar(QWidget):
    """A row of text tabs: the active one carries a 2px blue underline. Emits
    ``changed`` with the new index. ``trailing`` is an optional ``{index: widget}``
    placed just right of that tab's text (e.g. a per-tab Play/Stop button) with its
    own click handler, so clicking it does NOT select the tab."""

    changed = Signal(int)

    def __init__(self, labels, trailing=None, parent=None):
        super().__init__(parent)
        self._buttons = []
        self._cells = {}
        self._index = 0
        trailing = trailing or {}
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(4)
        for i, text in enumerate(labels):
            b = QPushButton(text)
            b.setObjectName("tab")
            b.setCursor(Qt.PointingHandCursor)
            b.setFlat(True)
            b.clicked.connect(lambda _=False, idx=i: self.set_index(idx, emit=True))
            self._buttons.append(b)
            extra = trailing.get(i)
            if extra is not None:
                cell = QWidget()
                b.setProperty("incell", "true")
                self._cells[i] = cell
                cbox = QHBoxLayout(cell)
                cbox.setContentsMargins(0, 0, 6, 0)
                cbox.setSpacing(4)
                cbox.addWidget(b)
                cbox.addWidget(extra, 0, Qt.AlignVCenter)
                row.addWidget(cell)
            else:
                row.addWidget(b)
        row.addStretch(1)
        self._refresh()

    def index(self):
        return self._index

    def set_index(self, i, emit=False):
        if not (0 <= i < len(self._buttons)) or i == self._index:
            return
        self._index = i
        self._refresh()
        if emit:
            self.changed.emit(i)

    def _refresh(self):
        for i, b in enumerate(self._buttons):
            b.setProperty("active", "true" if i == self._index else "false")
            b.style().unpolish(b)
            b.style().polish(b)
        self.update()

    def paintEvent(self, ev):
        super().paintEvent(ev)
        cell = self._cells.get(self._index)
        if cell is None:
            return
        r = cell.geometry()
        p = QPainter(self)
        p.fillRect(r.left(), r.bottom() - 1, r.width(), 2, QColor("#2f7fe0"))
        p.end()


def caption(text):
    lab = QLabel(text)
    lab.setObjectName("caption")
    return lab


# --------------------------------------------------------------------------- #
# Value formatters.
# --------------------------------------------------------------------------- #
def fmt_int(v):
    try:
        return f"{int(v):,}"
    except (TypeError, ValueError):
        return "--"


def fmt_float(v, places=2):
    try:
        return f"{float(v):.{places}f}"
    except (TypeError, ValueError):
        return "--"


# --------------------------------------------------------------------------- #
# Persisted-value setters (validated against the widget's range; a missing or
# out-of-range value leaves the default untouched).
# --------------------------------------------------------------------------- #
def set_int(widget, v):
    if isinstance(v, int) and not isinstance(v, bool) \
            and widget.minimum() <= v <= widget.maximum():
        widget.setValue(v)


def set_float(widget, v):
    if isinstance(v, (int, float)) and not isinstance(v, bool) \
            and widget.minimum() <= v <= widget.maximum():
        widget.setValue(float(v))


# --------------------------------------------------------------------------- #
# Layout helpers.
# --------------------------------------------------------------------------- #
def field(cap, widget):
    """A caption label stacked over its input widget."""
    host = QWidget()
    box = QVBoxLayout(host)
    box.setContentsMargins(0, 0, 0, 0)
    box.setSpacing(3)
    box.addWidget(caption(cap))
    box.addWidget(widget)
    return host


def make_tile(cap):
    """A stat tile {"frame", "value"}."""
    frame = QFrame()
    frame.setObjectName("tile")
    box = QVBoxLayout(frame)
    box.setContentsMargins(12, 10, 12, 10)
    box.setSpacing(2)
    value = QLabel("--")
    value.setObjectName("tilevalue")
    box.addWidget(value)
    box.addWidget(caption(cap))
    return {"frame": frame, "value": value}


# --------------------------------------------------------------------------- #
# CPU / GPU sampling.
# --------------------------------------------------------------------------- #
def read_cpu_sample():
    """``(idle, total)`` jiffies from /proc/stat, or None."""
    try:
        with open("/proc/stat") as f:
            parts = f.readline().split()
    except OSError:
        return None
    if len(parts) < 5 or parts[0] != "cpu":
        return None
    try:
        vals = [int(x) for x in parts[1:]]
    except ValueError:
        return None
    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
    return idle, sum(vals)


def gpu_available() -> bool:
    """True when nvidia-smi is on PATH (the GPU label is shown only then)."""
    return shutil.which("nvidia-smi") is not None


def read_gpu_percent():
    """GPU utilization percent via nvidia-smi, or None if unavailable / on error."""
    if not gpu_available():
        return None
    try:
        out = subprocess.run(
            ["nvidia-smi", "--query-gpu=utilization.gpu",
             "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=2.0)
        line = out.stdout.strip().splitlines()[0]
        return max(0, min(100, int(float(line.strip()))))
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        return None


# --------------------------------------------------------------------------- #
# Dark theme (Fusion + stylesheet).
# --------------------------------------------------------------------------- #
def apply_dark_theme(app: QApplication) -> None:
    app.setStyle("Fusion")
    pal = QPalette()
    bg, base, text, accent = (QColor("#1f1f24"), QColor("#2a2a31"),
                              QColor("#e6e6e6"), QColor("#3b82f6"))
    pal.setColor(QPalette.Window, bg)
    pal.setColor(QPalette.WindowText, text)
    pal.setColor(QPalette.Base, base)
    pal.setColor(QPalette.AlternateBase, bg)
    pal.setColor(QPalette.Text, text)
    pal.setColor(QPalette.Button, base)
    pal.setColor(QPalette.ButtonText, text)
    pal.setColor(QPalette.Highlight, accent)
    pal.setColor(QPalette.HighlightedText, QColor("#ffffff"))
    pal.setColor(QPalette.PlaceholderText, QColor(_SUBTLE))
    app.setPalette(pal)
    app.setStyleSheet("""
        QToolTip { color:#000000; background-color:#ffffff; border:1px solid #888888; }
        QFrame#section { border:1px solid #3a3a42; border-radius:8px; }
        QPushButton { background:#34343c; border:1px solid #45454f; border-radius:6px;
                      padding:5px 14px; }
        QPushButton:hover:enabled { background:#3d3d47; }
        QPushButton:pressed:enabled { background:#4e4e5a; }
        QPushButton:disabled { color:#6b6b72; border-color:#333; }
        QPushButton#playstop { background:#2f7fe0; border:1px solid #2f7fe0;
                      border-radius:6px; }
        QPushButton#playstop:hover:enabled { background:#3b82f6; border-color:#3b82f6; }
        QPushButton#playstop:pressed:enabled { background:#60a5fa; border-color:#60a5fa; }
        QPushButton#playstop[running="true"] { background:#c0392b; border-color:#c0392b; }
        QPushButton#playstop[running="true"]:hover:enabled { background:#d9513f; }
        QLineEdit { background:#2a2a31; border:1px solid #45454f; border-radius:5px;
                      padding:5px 8px; font-family:monospace; }
        QSpinBox { background:#2a2a31; border:1px solid #45454f; border-radius:5px;
                      padding:4px 8px; }
        QDoubleSpinBox { background:#2a2a31; border:1px solid #45454f;
                      border-radius:5px; padding:4px 8px; }
        QComboBox { background:#2a2a31; border:1px solid #45454f; border-radius:5px;
                      padding:5px 8px; }
        QComboBox:hover { border-color:#5a5a66; }
        QComboBox::drop-down { border:none; width:22px; }
        QComboBox QAbstractItemView { background:#2a2a31; border:1px solid #45454f;
                      selection-background-color:#2f7fe0; selection-color:#ffffff;
                      outline:none; }
        QLabel#foldtitle { font-weight:600; font-size:14px; padding:3px 10px;
                      border-radius:8px; }
        QLabel#foldtitle:hover { background:#34343c; }
        QFrame#foldbox { background:#24242a; border:1px solid #33333b; border-radius:8px; }
        QPushButton#tab { background:transparent; border:none;
                      border-bottom:2px solid transparent; border-radius:0;
                      padding:6px 10px; color:#8a8a92; font-weight:600; }
        QPushButton#tab:hover:enabled { background:transparent; color:#c6c6cd; }
        QPushButton#tab[active="true"] { color:#e6e6e6;
                      border-bottom:2px solid #2f7fe0; }
        QPushButton#tab[incell="true"] { border-bottom:none; }
        QLabel#logo { font-size:17px; font-weight:800; }
        QLabel#sectiontitle { font-weight:600; font-size:14px; }
        QLabel#caption { color:#8a8a92; font-size:11px; }
        QLabel#status { color:#c6c6cd; font-size:12px; }
        QLabel#status[invalid="true"] { color:#e06a5c; }
        QFrame#tile { background:#232329; border:1px solid #3a3a42;
                      border-radius:6px; }
        QLabel#tilevalue { color:#e6e6e6; font-size:20px; font-weight:700; }
        QScrollArea { background:transparent; border:none; }
        QWidget#topbar { border-bottom:1px solid #2c2c33; }
        QCheckBox { spacing:8px; }
        QCheckBox::indicator { width:16px; height:16px; border:1px solid #45454f;
                      border-radius:4px; background:#2a2a31; }
        QCheckBox::indicator:hover { border-color:#5a5a66; }
        QCheckBox::indicator:checked { background:#2f7fe0; border-color:#2f7fe0; }
        QCheckBox::indicator:disabled { background:#26262c; border-color:#333; }
    """)


# --------------------------------------------------------------------------- #
# Play / Stop toggle (icon-only).
# --------------------------------------------------------------------------- #
class PlayStopButton(QPushButton):
    """A button that paints a play triangle when stopped and a stop square when
    running; red while running. ``set_running`` flips the glyph and colour."""

    def __init__(self, parent=None, on_click=None,
                 play_tip="Start training", stop_tip="Stop training"):
        super().__init__(parent)
        self.setObjectName("playstop")
        self.setFixedSize(44, 34)
        self.setCursor(Qt.PointingHandCursor)
        self._running = False
        self._play_tip = play_tip
        self._stop_tip = stop_tip
        self.setToolTip(play_tip)
        self.setProperty("running", "false")
        if on_click is not None:
            self.clicked.connect(lambda *_: on_click())

    def set_running(self, running: bool) -> None:
        self._running = running
        self.setToolTip(self._stop_tip if running else self._play_tip)
        self.setProperty("running", "true" if running else "false")
        self.style().unpolish(self)
        self.style().polish(self)
        self.update()

    def paintEvent(self, ev) -> None:
        super().paintEvent(ev)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#ffffff"))
        cx, cy = self.width() / 2.0, self.height() / 2.0
        k = min(self.width() / 44.0, self.height() / 34.0)
        if self._running:
            h = 6 * k
            p.drawRoundedRect(QRectF(cx - h, cy - h, 2 * h, 2 * h), 2 * k, 2 * k)
        else:
            tri = QPainterPath()
            tri.moveTo(cx - 5 * k, cy - 7 * k)
            tri.lineTo(cx - 5 * k, cy + 7 * k)
            tri.lineTo(cx + 8 * k, cy)
            tri.closeSubpath()
            p.drawPath(tri)
        p.end()


# --------------------------------------------------------------------------- #
# Tab pages where only the current one is shown and laid out.
# --------------------------------------------------------------------------- #
class PageStack(QWidget):
    currentChanged = Signal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._lay = QVBoxLayout(self)
        self._lay.setContentsMargins(0, 0, 0, 0)
        self._pages = []
        self._cur = -1

    def addWidget(self, w):
        self._pages.append(w)
        self._lay.addWidget(w)
        if self._cur < 0:
            self._cur = 0
        w.setVisible(len(self._pages) - 1 == self._cur)

    def count(self):
        return len(self._pages)

    def widget(self, i):
        return self._pages[i]

    def currentIndex(self):
        return self._cur

    def setCurrentIndex(self, i):
        if not 0 <= i < len(self._pages) or i == self._cur:
            return
        self._cur = i
        for j, w in enumerate(self._pages):
            w.setVisible(j == i)
        self._lay.invalidate()
        self.updateGeometry()
        self.currentChanged.emit(i)

    def sizeHint(self):
        w = self._pages[self._cur] if 0 <= self._cur < len(self._pages) else None
        return w.sizeHint() if w is not None else super().sizeHint()

    def minimumSizeHint(self):
        w = self._pages[self._cur] if 0 <= self._cur < len(self._pages) else None
        return w.minimumSizeHint() if w is not None else super().minimumSizeHint()


class _ThinHandle(QSplitterHandle):
    """A splitter handle that paints only a thin bar centred in its (wider) grab
    area: grey normally, blue while hovered or dragged."""

    BAR = 4

    def __init__(self, orientation, parent):
        super().__init__(orientation, parent)
        self._hot = False
        self.setAttribute(Qt.WA_Hover, True)

    def enterEvent(self, ev):
        self._hot = True
        self.update()
        super().enterEvent(ev)

    def leaveEvent(self, ev):
        self._hot = False
        self.update()
        super().leaveEvent(ev)

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, True)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#2f7fe0") if self._hot else QColor("#2a2a31"))
        if self.orientation() == Qt.Horizontal:
            x = (self.width() - self.BAR) / 2
            p.drawRoundedRect(QRectF(x, 0, self.BAR, self.height()), 2, 2)
        else:
            y = (self.height() - self.BAR) / 2
            p.drawRoundedRect(QRectF(0, y, self.width(), self.BAR), 2, 2)
        p.end()


class ThinSplitter(QSplitter):
    """QSplitter whose handle is a thin centred bar with empty space either side
    (the handle width is the whole grab area; only BAR px of it is drawn)."""

    def createHandle(self):
        return _ThinHandle(self.orientation(), self)


class _FoldArrow(QObject):
    """Keeps a fold's title showing an arrow that matches its body: down when open,
    right when folded."""

    def __init__(self, title, body, name):
        super().__init__(body)
        self._title, self._body, self._name = title, body, name
        body.installEventFilter(self)
        self.sync()

    def sync(self):
        self._title.setText(("\u25be  " if not self._body.isHidden() else "\u25b8  ")
                            + self._name)

    def eventFilter(self, obj, ev):
        if ev.type() in (QEvent.Show, QEvent.Hide):
            self.sync()
        return False


def fold_box(title, body, name):
    """One container holding a fold's title (the header row, with an open/closed
    arrow) and its body, so the content sits inside the same box as its header."""
    box = QFrame()
    box.setObjectName("foldbox")
    v = QVBoxLayout(box)
    v.setContentsMargins(6, 4, 10, 10)
    v.setSpacing(6)
    v.addWidget(title)
    v.addWidget(body)
    body.setContentsMargins(4, 0, 0, 0)
    box._fold_arrow = _FoldArrow(title, body, name)
    return box
