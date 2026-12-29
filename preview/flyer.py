"""Flies some of the preview's drones, in a process of its own so drawing never waits.

Started by worker.py, which gives it a line to talk over (a file number). It gets what to fly
as a dict, "restart" or ("light", how much there is in the room, see room_light.py), and answers with ("trained", bool), ("problem", text) and, after every
decision, ("poses", moment, new, places, turns, targets, spinning, next spots, propeller
speeds, speeds, how hard each hit something and how fast it scrapes along the floor, how bright its lights are, how far from its target, seconds with the
next spot between the lines, where its red dot is, scores,
scores of the last flights, seconds left, battery charges, volts), and, if the first one makes a 3D map, now and then
("map", its points).
"""

from __future__ import annotations

import fcntl
import os
import sys
import time
import traceback
from multiprocessing.connection import Connection

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import numpy as np                                      # noqa: E402
import torch                                            # noqa: E402

from drone_nn import checkpoint, hardware as hw         # noqa: E402
from drone_nn import surroundings                       # noqa: E402
from drone_nn.config import best_path, latest_path      # noqa: E402
from drone_nn.flight import OFF_RPM, FlightEnv          # noqa: E402
from drone_nn.policy import VIEW, Pilot, fitted         # noqa: E402

REST = 0.9                      # of the time its pictures took
MAPPED = 0.1                    # s between two times it tells its map
LATE = 0.1                      # s behind the clock before it gives up catching up


class Flyer:
    def __init__(self, line: Connection):
        self.line = line
        self.job = line.recv()          # see _Crew in worker.py
        self.again = False
        self.env = None
        self._load()
        first, many = self.job["drones"]
        room, start = self.job["place"]
        self.env = FlightEnv(many, self.hz, self.job["settings"], room=room, start=start,
                             first=first)
        self.mapped, self.map_due = -1, 0.0     # what was told of its map, and when next
        self._take_turns()
        self.env.keep_next(self.job["same_next"])
        self.env.set_lamps(self.job["lamps"])
        self.last = np.full(many, np.nan)       # score of each drone's last finished flight
        self._begin()

    def _take_turns(self):
        """One process at a time draws what its cameras see. The graphics card gives everyone who wants
        it an equal part, so all at once they would leave next to nothing for the picture in the app."""
        look, turn = self.env.eyes.look, open(__file__)     # noqa: SIM115 - as long as this process

        def one_by_one(*what):
            if not self.job["nice"] or self.job["show"] != "all":
                return look(*what)
            fcntl.flock(turn, fcntl.LOCK_EX)
            began = time.perf_counter()
            try:
                return look(*what)
            finally:
                time.sleep(min(REST * (time.perf_counter() - began), 0.03))     # so the picture has the card to itself
                fcntl.flock(turn, fcntl.LOCK_UN)
        self.env.eyes.look = one_by_one

    def _load(self):
        """The network to fly, always taking its best action; an untrained one while there is none."""
        self.path = best_path() if self.job["show"] == "best" else latest_path()
        self.made = self._made()
        saved = checkpoint.load(self.path) if self.made else None
        self.pilot = Pilot()
        self.hz = self.job["settings"]["env"]["control_hz"]
        if saved is not None:
            self.pilot.load_state_dict(fitted(saved)["model"])
            self.hz = saved["control_hz"]
        self.line.send(("trained", saved is not None))
        if self.env is not None:
            self.env.set_control_hz(self.hz)
            self.env.fresh = np.ones(self.env.n, dtype=bool)    # to look at again

    def _made(self):
        try:
            return os.stat(self.path).st_mtime_ns
        except OSError:
            return None

    def _begin(self):
        """Every drone is at the start of a flight."""
        self.hits = self.scrapes = np.zeros(self.env.n)
        self.obs = self.env.observe()
        self.env.fresh = np.ones(self.env.n, dtype=bool)
        self.memory = self.pilot.blank(self.env.n)
        self.seen = torch.zeros(self.env.n, VIEW)
        self.amps = hw.amps_for(np.full((self.env.n, 4), self.env.hover)) + hw.board_amps(self.env.power.volts) + self.env.power.lamp_amps   # hovering, to begin with

    def _tell(self, moment, new):
        env = self.env
        self.line.send(("poses", moment, new, env.pos.copy(), env.quat.copy(), env.target.copy(),
                        env.power.rpm > OFF_RPM, env.next.copy(),
                        env.power.rpm.copy(), env.vel.copy(), self.hits, self.scrapes, env.lamps.level.copy(), env.dist.copy(), env.caught.copy(), env.dots(), env.score.copy(), self.last.copy(),
                        np.where(env.limited(), env.v["flight_time"] - env.time,
                                 env.power.seconds_left(self.amps)),
                        env.power.charge.copy(), env.power.volts.copy()))

    def _tell_map(self):
        """The first drone's 3D map, the one its network gets, if that is wanted and has changed."""
        maps, now = self.env.maps, time.perf_counter()
        if maps and self.job["points"] and self.job["drones"][0] == 0 and maps.version[0] != self.mapped and now >= self.map_due:
            self.mapped, self.map_due = int(maps.version[0]), now + MAPPED
            self.line.send(("map", maps.points(0)))

    def _hear(self):
        """Take in what the app wants now."""
        while self.line.poll():
            job = self.line.recv()
            if job == "restart":
                self.again = True
                continue
            if isinstance(job, tuple):
                self.env.set_light(job[1])
                continue
            was, self.job = self.job, job
            if job["points"] != was["points"]:
                self.mapped = -1
            hz = [j["settings"]["env"]["control_hz"] for j in (was, job)]
            if was["show"] != job["show"] or hz[0] != hz[1]:
                self._load()
                self.memory.zero_()             # another network's means nothing to it
            if was["settings"] != job["settings"]:
                stage = self.env.chosen
                self.env.apply(job["settings"])
                self.again |= self.env.chosen != stage
            if was["same_next"] != job["same_next"]:
                self.env.keep_next(job["same_next"])
            if was["lamps"] != job["lamps"]:
                self.env.set_lamps(job["lamps"])
            rooms = [(j["settings"]["env"]["surroundings"], surroundings.shape(j["settings"]["env"])) for j in (was, job)]
            if was["place"] != job["place"] or rooms[0] != rooms[1]:
                self.env.move(*job["place"])
                self.again = True
        if self.again:
            self.again = False
            self.env.restart()
            self._begin()
            self._tell(time.perf_counter(), np.ones(self.env.n, dtype=bool))

    def _step(self):
        """One decision of every drone. Returns whose flight is a new one."""
        env = self.env
        with torch.no_grad():
            if env.fresh.any():                 # the cameras are slower than the decisions
                new = torch.from_numpy(env.fresh)
                self.seen[new] = self.pilot.actor.see(torch.from_numpy(env.pictures[env.fresh]))
            action, self.memory = self.pilot.best_action(
                torch.from_numpy(self.obs), self.seen, self.memory)
        vel, floor = env.vel.copy(), env.grounded.copy()
        self.obs, _, ended, late, _, finished = env.step(action.numpy())
        env.photo_due = env.time + (env.photo_due - env.time)[0]     # their cameras together: far less work than each at its own moment
        self.amps += self.env.dt / 3.0 * (env.power.amps - self.amps)    # over some seconds, to read
        new = ended | late
        lies = env.grounded & ~new
        self.hits = np.where(env.touched, np.linalg.norm(vel, axis=1),
                             np.where(lies & ~floor, np.maximum(-vel[:, 2], 0.0), 0.0))
        self.scrapes = np.where(lies, np.linalg.norm(env.vel[:, :2], axis=1), 0.0)
        self.last[new] = [flight["score"] for flight in finished]
        if new.any():
            self.memory[torch.from_numpy(new)] = 0.0
        return new

    def run(self):
        due = checked = time.perf_counter()     # when the next decision is due
        self._tell(due, np.ones(self.env.n, dtype=bool))
        while True:
            self._hear()
            if not self.job["visible"] or self.job["paused"]:
                same = np.zeros(self.env.n, dtype=bool)
                self.hits = self.scrapes = np.zeros(self.env.n)
                self._tell(time.perf_counter(), same)       # with what was changed meanwhile
                self._tell_map()
                self.line.poll(None)            # sleeps until there is something to hear
                due = time.perf_counter()
                self._tell(due, same)           # to move on smoothly from here
                continue
            if due - checked > 1.0:             # follow the model file as it improves
                checked = due
                if self._made() not in (None, self.made):
                    self._load()
            due += self.env.dt
            new = self._step()
            self._tell(due, new)
            self._tell_map()
            wait = due - time.perf_counter()
            if wait > 0:
                self.line.poll(wait)
                time.sleep(max(0.0, due - time.perf_counter()))
            elif wait < -LATE:                  # too slow for this computer: slow motion
                due = time.perf_counter()


def main():
    torch.set_num_threads(1)                    # leave the cores to the trainer
    line = Connection(int(sys.argv[1]))
    try:
        Flyer(line).run()
    except (EOFError, BrokenPipeError, ConnectionResetError):   # the app is done with it
        pass
    except Exception as problem:                # noqa: BLE001
        traceback.print_exc()
        line.send(("problem", str(problem)))
    finally:
        sys.stdout.flush()
        os._exit(0)                             # skips the teardown of OpenGL and torch


if __name__ == "__main__":
    main()
