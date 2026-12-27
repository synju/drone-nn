"""The free-flying camera of the preview, with the controls of the Play tab.

The window tells it about the mouse and keys, the preview thread moves it once a frame.
"""

from __future__ import annotations

import math
import threading

import numpy as np

SLOWEST, FASTEST = 0.2, 15.0        # m/s
GAP = 0.06                          # m from the walls


class FreeCamera:
    def __init__(self):
        self.lock = threading.Lock()
        self.eye = None                         # m; None until it has seen the room
        self.yaw = self.pitch = 0.0
        self.pace = {"usual": 1.8, "fast": 5.0}     # m/s, without and with Shift
        self.speed = np.zeros(3)                # sideways, ahead, up
        self.land()

    # ---- from the window ------------------------------------------------- #
    def turn(self, right, down):
        with self.lock:
            self.turning += (right, down)

    def wish(self, sideways, ahead, up, fast):
        self.wanted, self.fast = (sideways, ahead, up), fast

    def faster(self, notches):
        gait = "fast" if self.fast else "usual"
        self.pace[gait] = min(FASTEST, max(SLOWEST, self.pace[gait] * math.exp(0.12 * notches)))

    def land(self):
        """The right button is up: glide to a stop."""
        self.wanted, self.fast = (0, 0, 0), False
        self.turning = np.zeros(2)

    def persist(self):
        eye = self.eye
        return {"eye": None if eye is None else [round(float(v), 4) for v in eye],
                "yaw": round(self.yaw, 4), "pitch": round(self.pitch, 4), "pace": dict(self.pace)}

    def restore(self, saved):
        eye = saved.get("eye")
        self.eye = np.array(eye, float) if eye and len(eye) == 3 else None
        self.yaw, self.pitch = float(saved.get("yaw", 0.0)), float(saved.get("pitch", 0.0))
        self.pace.update({k: float(v) for k, v in (saved.get("pace") or {}).items()
                          if k in self.pace})

    # ---- from the preview's thread ---------------------------------------- #
    def find(self, spot, room):
        """Go and stand where that place can be seen, when a wall of the building is in between."""
        if self.eye is None or room.inside(self.eye) == room.inside(spot):
            return
        above = np.array(spot, float) + (0.0, 0.0, 0.3)
        eyes = [e for e in (room.spot(above, 3.5, 1.0, 2.2, 0.15) for _ in range(8)) if e is not None]
        if eyes:
            self.eye = eye = max(eyes, key=lambda e: math.dist(e, spot))
            ahead = np.asarray(spot, float) - eye
            self.yaw, self.pitch = math.atan2(ahead[1], ahead[0]), math.atan2(ahead[2], math.hypot(ahead[0], ahead[1]))
            self.speed = np.zeros(3)

    def move(self, seconds, room):
        """One frame further. Returns (eye, right-up-back axes)."""
        if self.eye is None or room.blocked(self.eye, 0.0):   # the first time ever, or where there now is a wall
            self.eye, look = (np.array(v, float) for v in room.viewpoint())
            ahead = look - self.eye
            self.yaw = math.atan2(ahead[1], ahead[0])
            self.pitch = math.atan2(ahead[2], math.hypot(ahead[0], ahead[1]))
        with self.lock:                         # evenly, as movement arrives in lots
            part = self.turning * (1.0 if np.abs(self.turning).sum() < 0.2
                                   else 1.0 - math.exp(-60.0 * seconds))
            self.turning = self.turning - part
        self.yaw -= 0.003 * part[0]
        self.pitch = min(1.5, max(-1.5, self.pitch - 0.003 * part[1]))

        wish = np.array(self.wanted, float)
        if wish.any():
            wish *= self.pace["fast" if self.fast else "usual"] / np.linalg.norm(wish)
        self.speed += (wish - self.speed) * (1.0 - math.exp(-11.0 * seconds))
        c, s, up, out = (math.cos(self.yaw), math.sin(self.yaw),
                         math.sin(self.pitch), math.cos(self.pitch))
        ahead, right = np.array((c * out, s * out, up)), np.array((s, -c, 0.0))
        eye = self.eye + seconds * (ahead * self.speed[1] + right * self.speed[0]
                                    + (0.0, 0.0, self.speed[2]))
        most = room.reach
        eye = np.clip(eye, (-most[0], -most[1], 0.05), most)
        for n in range(3):                      # along a wall, not through it
            to = self.eye.copy()
            to[n] = eye[n]
            if not room.blocked(to, GAP):
                self.eye = to
        return self.eye, np.column_stack((right, np.cross(right, ahead), -ahead))
