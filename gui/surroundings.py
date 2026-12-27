"""Which environment to use, with the settings that mean something there. Training, the preview
and the Play tab each have one of these."""

from __future__ import annotations

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QVBoxLayout, QWidget

from drone_nn.surroundings import DEFAULTS, GARDENS, KINDS, LAYOUTS, LIGHTS, SETTINGS, TIMES, UPKEEPS

from .fields import choice, get, grid, number, on_change, put

NAMES = {"Workshop": "Random workshops"}
TIME_NAMES = ("Morning", "Midday", "Overcast", "Sunset", "Dusk", "Night, bare bulbs", "Night, strip lights",
              "Night, work light", "Moonlight", "Street light outside")
LIGHT_NAMES = ("Steady", "Flickering", "Dim", "Fading on and off", "Dark", "Storm with lightning")

WEATHERS = {"Random": "", "Clear": "clear", "Cloudy": "clouds", "Light drizzle": "light-drizzle", "Drizzle": "drizzle", "Light rain": "light-rain", "Rain": "rain",
             "Heavy rain": "heavy-rain", "Insane rain": "insane-rain", "Fog": "fog", "Fog banks": "banks"}      # as in the engine's daylight.cpp
LAYOUT_NAMES = ("One plain room", "L-shaped room", "Two rooms, open doorway", "Main room with side rooms",
                "Rooms along a corridor", "Dividing walls and pillars",
                "Kitchen and bathroom beside it", "Three rooms at the back", "Five rooms, short hall", "Five rooms, long hall")


def _inputs():
    """key: (caption, input)."""
    return {
        "time_of_day": ("Time of day", choice({"Random": "", **dict(zip(TIME_NAMES, TIMES))}, "")),
        "room_light": ("Room light", choice({"Random": "", **dict(zip(LIGHT_NAMES, LIGHTS))}, "", tip=(
            "How the light behaves. Flickering, dim and fading are about the lamps, and it is evening "
            "outside unless you choose a time of day. Dark and storm: night outside, all lamps off."))),
        "odd_light": ("Unusual light", number(DEFAULTS["odd_light"], 0, 100, step=5, suffix=" %", tip=(
            "With room light on Random: how often it is anything but steady."))),
        "layout": ("Layout", choice({"Random": "", **dict(zip(LAYOUT_NAMES, LAYOUTS))}, "", tip=(
            "The shape of the place. Its measurements, doorways and furniture stay random."))),
        "room_size": ("Room size", choice({"Random": "", "Small": "small", "Large": "large"}, "")),
        "clutter": ("Clutter", choice({"Random": "", "Tidy": "tidy", "Messy": "messy"}, "", tip=(
            "How much lies around on the floor, benches and shelves, and in the yard."))),
        "garden": ("Garden", choice({"Random": "", **dict(zip(("None", "A bit of both", "Mostly garden"), GARDENS))}, "", tip=(
            "How much of the plot is garden. The rest is yard."))),
        "upkeep": ("Upkeep outside", choice({"Random": "", **dict(zip(("Neat", "Lived-in", "Overgrown"), UPKEEPS))}, "", tip=(
            "How well the garden is kept: how high the grass and hedges stand, and how many weeds there are."))),
    }


class Surroundings(QWidget):
    changed = Signal()

    def __init__(self, tip="", columns=3, parent=None, weather=False):
        """weather: with a choice of that too. It is only drawn, so training has none."""
        super().__init__(parent)
        self.kind = choice({NAMES[kind]: kind for kind in KINDS}, KINDS[0], tip=tip)
        self.weather = choice(WEATHERS, "", tip="What it is like outside. It can change at any moment, in the same place.") if weather else None
        self.inputs, self.pages = {}, {}        # both per environment
        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(8)
        col.addWidget(grid([("Environment", self.kind)] + ([("Weather", self.weather)] if weather else []), columns))
        if weather:
            on_change(self.weather, self._on_change)
        for kind in KINDS:
            made = {key: one for key, one in _inputs().items() if key in SETTINGS[kind]}
            self.inputs[kind] = {key: widget for key, (_, widget) in made.items()}
            self.pages[kind] = grid(made.values(), columns)
            col.addWidget(self.pages[kind])
            for widget in self.inputs[kind].values():
                on_change(widget, self._on_change)
        on_change(self.kind, self._on_change)
        self._show()

    def _show(self):
        for kind, page in self.pages.items():
            page.setVisible(kind == get(self.kind))
        for inputs in self.inputs.values():
            if "odd_light" in inputs:
                inputs["odd_light"].parentWidget().setVisible(not get(inputs["room_light"]))     # with its caption

    def _on_change(self):
        self._show()
        self.changed.emit()

    def values(self):
        """As in the settings: of the chosen environment, and the usual for what it does not have."""
        kind = get(self.kind)
        return {"surroundings": kind, **DEFAULTS, **{key: get(widget) for key, widget in self.inputs[kind].items()}}

    def persist(self):
        return {"kind": get(self.kind), **({"weather": get(self.weather)} if self.weather is not None else {}), "settings": {
            kind: {key: get(widget) for key, widget in inputs.items()} for kind, inputs in self.inputs.items()}}

    def restore(self, saved):
        saved = saved if isinstance(saved, dict) else {}
        put(self.kind, saved.get("kind"))
        if self.weather is not None and "weather" in saved:
            put(self.weather, saved["weather"])
        for kind, inputs in self.inputs.items():
            for key, widget in inputs.items():
                put(widget, ((saved.get("settings") or {}).get(kind) or {}).get(key))
        self._show()
