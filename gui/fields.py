"""Settings inputs: building them, laying them out, and saving their values."""

from __future__ import annotations

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QCheckBox, QColorDialog, QGridLayout, QHBoxLayout, QPushButton, QVBoxLayout, QWidget,
)

from .common import (
    ClickableTitle, NoWheelComboBox, NoWheelDoubleSpinBox, NoWheelSpinBox, field,
    fold_box, set_float, set_int,
)

COLUMNS = 3


def number(value, low, high, decimals=0, step=1, suffix="", tip=""):
    """A spin box: whole numbers when ``decimals`` is 0."""
    if decimals:
        box = NoWheelDoubleSpinBox()
        box.setDecimals(decimals)
    else:
        box = NoWheelSpinBox()
    box.setRange(low, high)
    box.setSingleStep(step)
    box.setSuffix(suffix)
    box.setValue(value)
    box.setToolTip(tip)
    return box


def choice(options, value, tip=""):
    """A dropdown over ``{label: stored value}``."""
    box = NoWheelComboBox()
    for label, stored in options.items():
        box.addItem(label, stored)
    box.setCurrentIndex(box.findData(value))
    box.setCursor(Qt.PointingHandCursor)
    box.setToolTip(tip)
    return box


class ColourPick(QWidget):
    """A block of colour that opens a colour picker; "" is the standard colour."""

    changed = Signal()

    def __init__(self, title, tip=""):
        super().__init__()
        self.title, self.colour, self.picker = title, "", None
        self.block, self.back = QPushButton(), QPushButton("Reset")
        self.block.setToolTip(tip)
        self.back.setToolTip("Back to the standard colour")
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        row.addWidget(self.block, 1)
        row.addWidget(self.back)
        for button in (self.block, self.back):
            button.setCursor(Qt.PointingHandCursor)
        self.block.clicked.connect(self._pick)
        self.back.clicked.connect(lambda: self.set("", True))
        self.set("")

    def value(self):
        return self.colour

    def set(self, colour, tell=False):
        self.colour = colour
        self.block.setText("" if colour else "Standard")
        self.block.setStyleSheet(f"background:{colour}; border:1px solid #5a5a66;" if colour else "")
        self.back.setVisible(bool(colour))
        if tell:
            self.changed.emit()

    def _pick(self):
        """The drone takes on each colour while you choose; Cancel brings back the old one."""
        if self.picker is not None:
            self.picker.raise_()
            return
        was = self.colour
        picker = self.picker = QColorDialog(QColor(was or "#c9201f"), self)
        picker.setOption(QColorDialog.DontUseNativeDialog)      # the desktop's own does not tell while choosing
        picker.setWindowTitle(f"{self.title} colour")
        picker.currentColorChanged.connect(lambda c: self.set(c.name(), True))
        picker.accepted.connect(lambda: self.set(picker.currentColor().name(), True))
        picker.rejected.connect(lambda: self.set(was, True))
        picker.finished.connect(self._closed)
        picker.show()

    def _closed(self, _result):
        self.picker.deleteLater()
        self.picker = None


def get(widget):
    if isinstance(widget, NoWheelComboBox):
        return widget.currentData()
    if isinstance(widget, QCheckBox):
        return widget.isChecked()
    return widget.value()


def put(widget, value):
    """Set a saved value; anything missing or out of range leaves the default."""
    if isinstance(widget, NoWheelComboBox):
        i = widget.findData(value)
        if i >= 0:
            widget.setCurrentIndex(i)
    elif isinstance(widget, QCheckBox):
        if isinstance(value, bool):
            widget.setChecked(value)
    elif isinstance(widget, ColourPick):
        if isinstance(value, str) and (not value or QColor(value).isValid()):
            widget.set(value)
    elif isinstance(widget, NoWheelSpinBox):
        set_int(widget, value)
    else:
        set_float(widget, value)


def on_change(widget, slot):
    if isinstance(widget, NoWheelComboBox):
        widget.currentIndexChanged.connect(lambda *_: slot())
    elif isinstance(widget, QCheckBox):
        widget.toggled.connect(lambda *_: slot())
    else:
        widget.valueChanged.connect(lambda *_: slot())


def with_switch(widget):
    """(cell, checkbox): an On tick box beside an input that it enables."""
    on = QCheckBox("On")
    on.setChecked(True)
    on.toggled.connect(widget.setEnabled)
    cell = QWidget()
    row = QHBoxLayout(cell)
    row.setContentsMargins(0, 0, 0, 0)
    row.setSpacing(6)
    row.addWidget(on)
    row.addWidget(widget, 1)
    return cell, on


def grid(cells, columns=COLUMNS):
    """A widget laying out ``[(caption, widget)]``, ``columns`` to a row."""
    host = QWidget()
    lay = QGridLayout(host)
    lay.setContentsMargins(0, 0, 0, 0)
    lay.setHorizontalSpacing(8)
    lay.setVerticalSpacing(8)
    for i, (text, widget) in enumerate(cells):
        lay.addWidget(field(text, widget), i // columns, i % columns)
    for c in range(columns):
        lay.setColumnStretch(c, 1)
    return host


def fold(name, content, changed):
    """(box, body): a folding section around ``content``, folded to begin with."""
    title, body = ClickableTitle(name), QWidget()
    lay = QVBoxLayout(body)
    lay.setContentsMargins(0, 0, 0, 0)
    lay.addWidget(content)
    body.setVisible(False)

    def toggle():
        # Wrapped captions make Qt settle the layout in two passes, so drawing waits
        # until it has settled instead of showing the page jump.
        window = title.window()
        window.setUpdatesEnabled(False)
        body.setVisible(body.isHidden())
        changed()
        QTimer.singleShot(60, lambda: window.setUpdatesEnabled(True))

    title.clicked.connect(toggle)
    return fold_box(title, body, name), body
