"""The preview's sound, for the plain and the nice view: made by the same code as in the Play tab
(../flying, hearing_ in watching.h there)."""

from __future__ import annotations

import ctypes
import sys
import time

import numpy as np

from drone_nn.drones import told as chosen

from .room_view import library

EVERY = 1 / 40                                  # s between two times it is told what to sound like


class PreviewSound:
    def __init__(self, heard):
        """heard(): what there is to hear now, None for nothing. See PreviewWorker.heard."""
        self.heard = heard
        self.lib = self.hearing = None
        self.tried = self.on = False
        self.due = 0.0

    def play(self, loud):
        """Once for every picture. loud: the propellers, 0 to 100; at 0 nothing at all is heard."""
        now = time.perf_counter()
        if now < self.due:
            return
        self.due = now + EVERY
        if not self.tried:
            self.tried = True
            try:
                self.lib = library()
                self.hearing = self.lib.hearing_start(chosen())
            except OSError as problem:
                print("The drones can't be heard:", problem, file=sys.stderr)
        if not self.hearing:
            return
        drones = self.heard()                   # also while silent, so old bumps are not heard later
        if drones is None or not loud:
            self.hush()
            return
        self.on = True
        told = np.array([(k, near, *sides, *rpm, np.linalg.norm(speed), scrapes, hit)
                         for k, near, sides, rpm, speed, scrapes, hit in drones], np.float32)
        self.lib.hearing_now(self.hearing, told.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), len(told), loud / 100)

    def hush(self):
        if self.on:
            self.on = False
            self.lib.hearing_quiet(self.hearing)

    def close(self):
        """Until it is next to be heard: then it is that of the chosen drone."""
        hearing, self.hearing, self.tried, self.on = self.hearing, None, False, False
        if hearing:
            self.lib.hearing_end(hearing)
