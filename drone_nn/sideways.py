"""How far a drone has moved, from its 3D sensors, so that it knows it in the dark too.

It remembers what the six sensors saw at one moment, as a small flat patch per zone, and lays every new
reading over that: how far the new points lie off those patches says how far off it is about its own place.
A Kalman filter weighs that against the speed from the floor camera, which is good in the light and
blind in the dark. It needs no map, nothing in the room and no light, only something near enough to see
(4 m at most, about 1.3 m for grey things) that is not all alike along one direction: in a bare corridor it does
not feel how far along it is.

Only what a real drone has goes in: the readings, and where and how it thinks it is. All in arrays, for
many drones at once.
"""

from __future__ import annotations

import numpy as np

from . import hardware as hw

SIDE = hw.DEPTH_SIDE
MOVED, TURNED = 0.35, 0.2               # m and rad from what it remembers: then it remembers what it sees now
FEWEST = 0.35                           # of the points it remembers that must be found back, or the same
OFF = 0.15                              # m off a patch: that is something else
ROUGH = 0.15                            # how far off flat a patch may be, of its distance; the rougher, the less it counts
ENOUGH = 6                              # of the 9 zones of a patch that must see something
DOUBT = 2.0                             # times the sensor's own error: neighbours are wrong together
LEAST = 0.01                            # m, how well it knows its place at best
SURE = 5.0                              # times what the errors alone would seem to tell: less is not believed
TILTS = 2.0 * hw.TILT_ERROR ** 2        # what the errors of then and now may differ by: how it is turned
HEIGHTS = 2.0 * hw.HEIGHT_ERROR ** 2    # and how high it is


def _zones():
    """(6, 3, 3) each sensor's own axes on the drone: ahead, left, up as columns; (64, 3) the middle of each zone in those,
    1 ahead; (64, 9) which zones make up its patch; (64, 3, 9) what turns their nearness into a plane."""
    rays = hw.depth_rays().mean(axis=2)
    ahead = rays.mean(axis=1)
    ahead /= np.linalg.norm(ahead, axis=1, keepdims=True)
    left = rays[:, SIDE - 1] - rays[:, 0]       # along the top row, to the right
    left -= (left * ahead).sum(axis=1, keepdims=True) * ahead
    left /= -np.linalg.norm(left, axis=1, keepdims=True)
    axes = np.stack((ahead, left, np.cross(ahead, left)), axis=2)
    zone = rays[0] @ axes[0]
    zone /= zone[:, :1]
    row, column = np.divmod(np.arange(SIDE * SIDE), SIDE)
    by = np.arange(-1, 2)
    patch = ((np.clip(row, 1, SIDE - 2)[:, None, None] + by[:, None]) * SIDE
             + np.clip(column, 1, SIDE - 2)[:, None, None] + by).reshape(-1, 9)
    return axes, zone, patch, np.linalg.pinv(zone[patch])


AXES, ZONE, PATCH, PLANE = _zones()
LENGTH = np.linalg.norm(ZONE, axis=1)
SQUARES = ZONE[PATCH][..., None] * ZONE[PATCH][..., None, :]
# How much an even surface seems to slope, for an error of 1 share of the distance.
SLOPE = (PLANE[:, 1:] ** 2).sum(axis=(1, 2)).mean() / 2


class Sideways:
    def __init__(self, n: int, places):
        """``places`` (6, 3): where the sensors sit on the drone."""
        many = len(AXES)
        self.places = places
        self.far = np.zeros((n, many, SIDE * SIDE))         # the last readings, m; 0 = nothing seen
        self.spots = np.zeros((n, many, SIDE * SIDE, 3))    # and where that is, as far as the drone knows
        self.arms = np.zeros_like(self.spots)               # the same from the drone's middle
        self.eye = np.zeros((n, many, 3))                   # where the sensor was
        self.turn = np.zeros((n, many, 3, 3))               # and its axes
        self.kept = np.zeros((n, many, SIDE * SIDE, 3))     # what it remembers: a plane per zone, 1 = plane @ spot
        self.good = np.zeros((n, many, SIDE * SIDE), dtype=bool)
        self.rough = np.zeros((n, many, SIDE * SIDE))       # how far off flat it is, of its distance
        self.kept_eye, self.kept_turn = np.zeros_like(self.eye), np.zeros_like(self.turn)
        self.doubt = np.zeros((n, 4, 4))                    # of its place since then and its speed, sideways

    def read(self, who, side, depth, place, turn):
        """New readings of these sensors, 1 = touching and 0 = nothing, taken where the drone thinks it is."""
        far = np.where(depth > 0.0, hw.DEPTH_MAX * (1.0 - depth), 0.0)
        axes = turn @ AXES[side]
        middle = np.einsum("kij,kj->ki", turn, self.places[side])
        arms = middle[:, None] + (far / LENGTH)[..., None] * np.einsum("kij,zj->kzi", axes, ZONE)
        self.far[who, side], self.arms[who, side] = far, arms
        self.spots[who, side] = place[:, None] + arms
        self.eye[who, side], self.turn[who, side] = place + middle, axes

    def start(self, i: int, speed_doubt: float):
        """A new flight, with one reading of every sensor."""
        self.doubt[i] = np.diag((0.0, 0.0, speed_doubt ** 2, speed_doubt ** 2))
        self._keep(np.array([i]))

    def shift(self, who, by, kept=True):
        """The drone now thinks it is ``by`` (k, 2) elsewhere, and so is what it saw last. ``kept``: also what it remembers."""
        self.spots[who, ..., :2] += by[:, None, None]
        self.eye[who, ..., :2] += by[:, None]
        if kept:
            self.kept_eye[who, ..., :2] += by[:, None]

    def _keep(self, who):
        seen = self.far[who] > 0.0
        near = np.where(seen, LENGTH / np.where(seen, self.far[who], 1.0), 0.0)     # 1 / how far ahead: on a flat surface that is even
        near, seen = near[..., PATCH], seen[..., PATCH]
        many = seen.sum(axis=-1)
        sums = np.einsum("kszj,zjab->kszab", seen, SQUARES) + 1e-6 * np.eye(3)
        plane = np.linalg.solve(sums, np.einsum("zja,kszj->ksza", ZONE[PATCH], near)[..., None])[..., 0]
        flat = np.einsum("zja,ksza->kszj", ZONE[PATCH], plane)
        middle = near.sum(axis=-1) / np.maximum(many, 1)
        rough = np.sqrt((seen * (flat - near) ** 2).sum(axis=-1) / np.maximum(many - 3, 1)) / np.maximum(middle, 1e-6)
        self.kept[who], self.rough[who], self.good[who] = plane, rough, (many >= ENOUGH) & (rough < ROUGH)
        self.kept_eye[who], self.kept_turn[who] = self.eye[who], self.turn[who]
        self.doubt[who, :2] = 0.0
        self.doubt[who, :, :2] = 0.0

    def wait(self, dt: float, size, seconds):
        """Time passes: the speed from the floor camera is off by ``size`` m/s (n,), and that changes in ``seconds``."""
        keep = np.exp(-dt / seconds)
        p = self.doubt
        p[:, :2] += dt * p[:, 2:]
        p[:, :, :2] += dt * p[:, :, 2:]
        p[:, 2:] *= keep[:, None, None]
        p[:, :, 2:] *= keep[:, None, None]
        p[:, 2, 2] += size ** 2 * (1.0 - keep ** 2)
        p[:, 3, 3] += size ** 2 * (1.0 - keep ** 2)

    def compare(self, who, light):
        """Lay the last readings of these drones over what they remember. Returns how far off each is about its place
        (k, 2) and its speed (k, 2). ``light`` (k,): 0 in the dark, 1 at 5 klux, for how good the sensors are."""
        eye, turn = self.kept_eye[who], self.kept_turn[who]
        spots = np.einsum("ksji,kszj->kszi", turn, self.spots[who] - eye[:, :, None])
        ahead = np.maximum(spots[..., 0], 1e-3)
        zone = hw.DEPTH_VIEW / SIDE
        column, row = (np.floor((hw.DEPTH_VIEW / 2 - np.arctan(spots[..., k] / ahead)) / zone).astype(int) for k in (1, 2))
        there = (self.far[who] > 0.0) & (spots[..., 0] > 0.05) & (column >= 0) & (column < SIDE) & (row >= 0) & (row < SIDE)
        at = np.where(there, row * SIDE + column, 0)
        plane = np.take_along_axis(self.kept[who], at[..., None], 2)
        there &= np.take_along_axis(self.good[who], at, 2)
        long_ = np.maximum(np.linalg.norm(plane, axis=-1), 1e-6)
        off = ((plane * spots).sum(axis=-1) - 1.0) / long_
        there &= np.abs(off) < OFF
        error = DOUBT * np.maximum(self.far[who], 0.2) * (
            hw.DEPTH_ERROR[0] + (hw.DEPTH_ERROR[1] - hw.DEPTH_ERROR[0]) * light[:, None, None])
        error = np.hypot(error, self.far[who] * np.take_along_axis(self.rough[who], at, 2))
        weight = there / error ** 2 * np.minimum(1.0, error / np.maximum(np.abs(off), 1e-9))
        # Which way each patch faces, and what being off a little does: sideways, in height, and in how it is turned.
        face = np.einsum("ksij,kszj->kszi", turn, plane / long_[..., None])
        does = np.concatenate((face, np.cross(self.arms[who], face)), axis=-1).reshape(len(who), -1, 6)
        weight, off = weight.reshape(len(who), -1), off.reshape(len(who), -1)
        weighed = does * weight[..., None]
        know, says = does.transpose(0, 2, 1) @ weighed, np.einsum("kpi,kp->ki", weighed, off)
        know[:, range(2, 6), range(2, 6)] += (1.0 / HEIGHTS, *[1.0 / TILTS] * 3)
        part = np.linalg.solve(know[:, 2:, 2:], np.concatenate((know[:, 2:, :2], says[:, 2:, None]), axis=2))
        says = says[:, :2, None] - know[:, :2, 2:] @ part[..., 2:]
        know = know[:, :2, :2] - know[:, :2, 2:] @ part[..., :2]
        # Errors make a flat floor look a little bumpy, and that would tell it that it did not move.
        share = hw.DEPTH_ERROR[0] + (hw.DEPTH_ERROR[1] - hw.DEPTH_ERROR[0]) * light
        fake = SLOPE * share ** 2 * weight.sum(axis=1)
        much, ways = np.linalg.eigh((know + know.transpose(0, 2, 1)) / 2.0)
        real = much > SURE * fake[:, None]
        less = np.where(real, (much - fake[:, None]) / np.maximum(much, 1e-9), 0.0)
        says = (ways * less[:, None]) @ (ways.transpose(0, 2, 1) @ says)
        know = (ways * (less * much)[:, None]) @ ways.transpose(0, 2, 1)
        one = np.eye(2)
        both = np.linalg.solve(one + LEAST ** 2 * know, np.concatenate((know, says), axis=2))
        know, says = both[..., :2], both[..., 2:]
        p = self.doubt[who]
        gain = p[:, :, :2] @ np.linalg.inv(one + know @ p[:, :2, :2])
        change = (gain @ says)[..., 0]
        p = p - gain @ know @ p[:, :2]
        self.doubt[who] = (p + p.transpose(0, 2, 1)) / 2.0
        self.shift(who, -change[:, :2], kept=False)

        # Too far from there, turned away or too little found back: from now on it goes by what it sees now.
        moved = np.linalg.norm(self.eye[who, 0] - eye[:, 0], axis=1) > MOVED
        turned = (self.turn[who, 0] * turn[:, 0]).sum(axis=(1, 2)) < 1.0 + 2.0 * np.cos(TURNED)
        few = there.sum(axis=(1, 2)) < FEWEST * np.maximum(self.good[who].sum(axis=(1, 2)), 1)
        again = who[moved | turned | few]
        if len(again):
            self._keep(again)
        return change[:, :2], change[:, 2:]
