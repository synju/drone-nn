"""What lies over a live picture, in the Play tab and in the trainer's preview."""

from __future__ import annotations

import math

from PySide6.QtCore import QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QFontMetrics, QPainter, QPen
from PySide6.QtWidgets import QWidget


def bold(widget):
    """The widget's font, small and bold, with digits of one width."""
    font = QFont(widget.font())
    font.setPixelSize(12)
    font.setBold(True)
    font.setFeature(QFont.Tag("tnum"), 1)
    return font


def card(widget):
    """A painter on the dark, rounded back that everything over the picture has."""
    paint = QPainter(widget)
    paint.setRenderHint(QPainter.Antialiasing)
    paint.setPen(Qt.NoPen)
    paint.setBrush(QColor(16, 16, 20, 166))
    paint.drawRoundedRect(widget.rect(), 6, 6)
    paint.setPen(QColor("#ffffff"))
    return paint


class Battery(QWidget):
    """What is left in the drone's battery."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.setFont(bold(self))
        self.charge, self.volts = 1.0, 25.2
        size = QFontMetrics(self.font())
        self.setFixedSize(60 + size.horizontalAdvance("100%") + 8 + size.horizontalAdvance("25.2 V") + 10, size.height() + 12)
        self.hide()

    def show_charge(self, charge, volts):
        self.charge, self.volts = charge, volts
        self.update()
        self.show()

    def paintEvent(self, _event):
        paint, low = card(self), QColor("#f59e0b" if self.charge < 0.2 else "#ffffff")
        size, middle = QFontMetrics(self.font()), self.height() / 2
        paint.setPen(QPen(QColor("#ffffff"), 2))
        paint.setBrush(Qt.NoBrush)
        paint.drawRoundedRect(QRectF(11, middle - 8, 38, 16), 3, 3)
        paint.fillRect(QRectF(51, middle - 4, 3, 8), QColor("#ffffff"))
        paint.fillRect(QRectF(13, middle - 6, 34 * self.charge, 12), low)
        paint.setPen(low)
        paint.drawText(QRectF(60, 0, size.horizontalAdvance("100%"), self.height()), Qt.AlignRight | Qt.AlignVCenter,
                       f"{math.ceil(100 * self.charge)}%")
        paint.setPen(QColor(255, 255, 255, 190))
        paint.drawText(QRectF(0, 0, self.width() - 10, self.height()), Qt.AlignRight | Qt.AlignVCenter, f"{self.volts:.{2 if self.volts < 10 else 1}f} V")


class Slider(QWidget):
    """An upright one: drag it, or turn the wheel over it."""

    changed = Signal()
    WIDE, ABOVE, BELOW = 52, 30, 40             # of the bar: the number, and what it is

    def __init__(self, name, unit, low, high, step, parent=None):
        super().__init__(parent)
        self.name, self.unit, self.low, self.high, self.step = name, unit, low, high, step
        self.value = low
        self.setFont(bold(self))
        self.setCursor(Qt.SizeVerCursor)
        self.hide()

    def set_value(self, value):
        self.value = max(self.low, min(self.high, round(round(value / self.step) * self.step, 1)))
        self.update()

    def fit(self, high):
        self.setFixedSize(self.WIDE, self.ABOVE + round(min(200, 0.4 * high)) + self.BELOW)

    def _slide(self, event):
        bar = self.height() - self.ABOVE - self.BELOW
        self.set_value(self.low + (self.high - self.low) * (1 - (event.position().y() - self.ABOVE) / bar))
        self.changed.emit()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self._slide(event)
        else:
            event.ignore()

    def mouseMoveEvent(self, event):
        if event.buttons() & Qt.LeftButton:
            self._slide(event)

    def wheelEvent(self, event):
        turned = event.angleDelta().y()
        if turned:
            self.set_value(self.value + (self.step if turned > 0 else -self.step))
            self.changed.emit()
        event.accept()

    def paintEvent(self, _event):
        paint = card(self)
        wide, bar = self.width(), self.height() - self.ABOVE - self.BELOW
        paint.drawText(QRectF(0, 6, wide, 18), Qt.AlignCenter, f"{self.value:.{1 if self.step < 1 else 0}f}")
        paint.setPen(QPen(QColor("#ffffff"), 2))
        paint.setBrush(Qt.NoBrush)
        paint.drawRoundedRect(QRectF(wide / 2 - 7, self.ABOVE + 1, 14, bar - 2), 3, 3)
        full = (bar - 8) * (self.value - self.low) / (self.high - self.low)
        paint.fillRect(QRectF(wide / 2 - 4, self.ABOVE + bar - 4 - full, 8, full), QColor("#ffffff"))
        font = QFont(self.font())
        font.setBold(False)
        font.setPixelSize(11)
        paint.setFont(font)
        paint.setPen(QColor(255, 255, 255, 190))
        paint.drawText(QRectF(0, self.height() - 34, wide, 14), Qt.AlignCenter, self.name)
        paint.drawText(QRectF(0, self.height() - 20, wide, 14), Qt.AlignCenter, self.unit)
