"""The colours the preview's drones can be given, part by part. Only for show: the drones being
trained keep their own. Which parts there are: hw.PARTS, of the chosen drone."""

from __future__ import annotations

import numpy as np


def light(colour):
    """(3,) of a colour like "#c9201f", as light."""
    c = np.array([int(colour[k:k + 2], 16) for k in (1, 3, 5)]) / 255
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
