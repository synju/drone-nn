"""The colours the preview's drones can be given, part by part. Only for show: the drones being
trained keep their own."""

from __future__ import annotations

import numpy as np

PARTS = {"arms": "Arms", "holders": "Motor holders", "motors": "Motors", "propellers": "Propellers",
         "base": "Base", "battery": "Battery", "camera": "Camera", "sensors": "Sensors"}
# What each part is made of in crazyflie.xml.
MADE_OF = {"propeller_plastic": "propellers", "white": "holders", "burnished_chrome": "motors", "polished_plastic": "battery",
           "medium_gloss_plastic": "base", "deck_board": "base", "body_frame_plastic": "base", "laser": "sensors"}
ARM = 0.0145                        # m from the middle, along both sides: there the frame is an arm


def light(colour):
    """(3,) of a colour like "#c9201f", as light."""
    c = np.array([int(colour[k:k + 2], 16) for k in (1, 3, 5)]) / 255
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def part_of(material, place):
    """Which part something in the drone's model belongs to, or None."""
    if material == "burnished_chrome" and abs(place[1]) < 0.001 and place[0] < -0.015:
        return None                 # the USB socket on a board
    if material == "chip" and place[0] > 0.018:
        return "camera"
    return MADE_OF.get(material)
