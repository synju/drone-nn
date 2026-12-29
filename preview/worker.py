"""The preview: drones flown by a saved network in one room, drawn at 60 fps.

A thread inside the app draws, off-screen, because an OpenGL context belongs to one thread.
The flying is done by processes of their own, see flyer.py, that share the drones.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
import threading
import time
from collections import deque
from multiprocessing import Pipe

import numpy as np
from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtGui import QImage

from drone_nn import hardware as hw
from drone_nn import surroundings
from drone_nn.config import xml_path
from drone_nn.room_light import RoomLight, choose, shown
from drone_nn.stages import STAGES

FRAME = 1.0 / 60.0
FOVY = 60.0                     # degrees, the free camera
MOST = 2560                     # pixels, the widest picture drawn
EACH = 9                        # drones per process
HEARD = 8                       # drones, the nearest ones
MOTORS = np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]])     # which corner 1 to 4 are at, ahead and left
FLYER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "flyer.py")


class Wishes:
    """What the preview should show. The window changes these while it runs."""

    def __init__(self):
        self.show = "best"              # "all" | "best" | "latest"
        self.targets = True
        self.lines = True               # from each drone to its target
        self.center = True              # the two lines in the drone's own view
        self.target_size = 0.025        # m across a target
        self.paused = False             # everything stands still but the camera
        self.same_next = False          # first stage: the next spot is in one place every flight
        self.lamps = None, None         # the drone's front and bottom light: on, off or by themselves (None)
        self.points = True              # the 3D points its scanner found, for a drone that has one
        self.drone_view = False
        self.size = (800, 560)          # pixels
        self.mini = False               # the drone's view as well, in a corner
        self.head = ""                  # the droid's head on every drone, "" for none; see heads.py
        self.colours = {}               # of the drone's parts, for those with one of your own; see dress.py
        self.rooms = {}                 # the environment and its settings, instead of the training's
        self.nice = False               # our engine draws the picture, see state()
        self.visible = True             # nothing is flown or drawn while nobody can see it

    @property
    def through_lens(self):
        return self.drone_view and self.show != "all"


def colours(n):
    """(n, 3) clearly different colours, in the light the pictures are made with."""
    hue = 6.0 * ((0.07 + 0.618034 * np.arange(n)) % 1.0)[:, None]
    bright = np.clip(np.abs((hue + (0.0, 4.0, 2.0)) % 6.0 - 3.0) - 1.0, 0.0, 1.0)
    return (0.25 + 0.75 * bright) ** 2.2


class _Crew:
    """The processes that fly the drones, and where those are."""

    def __init__(self, many: int, job: dict):
        self.many, self.job = many, job
        self.lines, self.runs, self.poses = [], [], []
        self.late, self.lag = [], []            # s that poses came after their moment; see now()
        self.trained = None
        self.guard = threading.Lock()           # the nice view asks from another thread
        self.light = None                       # in the room, as they know it
        self.map = None                         # the points (n, 3) of the first one's 3D map
        self.hits = np.zeros(many)              # how hard each hit something, not heard yet
        # Two cores each for the sensors' rays, resting in between.
        quiet = {**os.environ, "OMP_THREAD_LIMIT": "2", "OMP_WAIT_POLICY": "passive"}
        count = -(-many // EACH)
        cuts = np.linspace(0, many, count + 1).astype(int)
        self.slices = [(int(a), int(b - a)) for a, b in zip(cuts, cuts[1:])]
        for part in self.slices:
            ours, theirs = Pipe()
            self.runs.append(subprocess.Popen(
                [sys.executable, FLYER, str(theirs.fileno())], pass_fds=[theirs.fileno()],
                stdin=subprocess.DEVNULL, env=quiet))
            theirs.close()
            self.lines.append(ours)
            self.poses.append(deque(maxlen=16))
            self.late.append(deque([0.01], maxlen=30))
            self.lag.append(0.01)
            ours.send({**job, "drones": part})

    def ask(self, job: dict):
        if job != self.job:
            self.job = job
            for line, part in zip(self.lines, self.slices):
                line.send({**job, "drones": part})

    def shine(self, now):
        """The light in the room is like this now, see room_light.py."""
        if now != self.light:
            self.light = now
            for line in self.lines:
                line.send(("light", now))

    def restart(self):
        for line in self.lines:
            line.send("restart")

    def hear(self):
        for line, poses, late, (first, count) in zip(self.lines, self.poses, self.late, self.slices):
            try:
                while line.poll():
                    kind, *what = line.recv()
                    if kind == "poses":
                        with self.guard:
                            poses.append(what)
                            ours = self.hits[first:first + count]
                            np.maximum(ours, what[9], out=ours)
                        late.append(time.perf_counter() - what[0])
                    elif kind == "map":
                        self.map = what[0]
                    elif kind == "trained":
                        self.trained = what[0]
                    else:
                        raise RuntimeError(what[0])
            except (EOFError, ConnectionResetError):
                raise RuntimeError("the flying ended unexpectedly") from None

    def ready(self):
        return all(self.poses)

    def now(self):
        """(places, body to world, which propellers turn, how bright the lights are), targets, next spots, red dots, of all drones at this moment,
        between the two decisions around it, so they move evenly at any decision rate. Drawn a
        little behind the flying, as much as poses come late, so there is always a next one."""
        from drone_nn.flight import rotations
        with self.guard:
            lately = [list(poses) for poses in self.poses]
        parts = []
        for n, poses in enumerate(lately):
            self.lag[n] += 0.05 * (min(max(self.late[n]), 0.1) + 0.004 - self.lag[n])
            moment = time.perf_counter() - self.lag[n]
            k = len(poses) - 1
            while k and poses[k - 1][0] > moment:
                k -= 1
            after, before = poses[k], poses[max(k - 1, 0)]
            span = after[0] - before[0]
            part = min(max((moment - before[0]) / span, 0.0), 1.0) if span > 0 else 1.0
            _, new, place, turn, target, spinning, later, *_ = after
            lamps, dots = after[11], after[14]
            was, turned = (np.where(new[:, None], now, then)            # no gliding to a new start
                           for then, now in ((before[2], place), (before[3], turn)))
            turn = np.where((turned * turn).sum(1, keepdims=True) < 0, -turn, turn)
            parts.append((was + part * (place - was), turned + part * (turn - turned), spinning, lamps, target, later, dots))
        place, turn, spinning, lamps, target, later, dots = (np.concatenate(p) for p in zip(*parts))
        return (place, rotations(turn / np.linalg.norm(turn, axis=1, keepdims=True)), spinning, lamps), target, later, dots

    def heard(self, eye, yaw):
        """The nearest drones, for hearing_now() in ../flying/watching.h: which one, how loud from there, where
        its motors are (-1 left to 1 right), their speeds, its speed, how fast it scrapes and how hard
        it hit something since the last time. eye None: heard from the first drone itself."""
        from drone_nn.flight import rotations
        with self.guard:
            lately = [poses[-1] for poses in self.poses]
            hits, self.hits = self.hits, np.zeros(self.many)
        place, turn, rpm, speed, scrapes = (np.concatenate([poses[k] for poses in lately]) for k in (2, 3, 7, 8, 10))
        if eye is None:
            near, sides, order = np.ones(1), -0.4 * MOTORS[None, :, 1], [0]
        else:
            far = np.maximum(np.linalg.norm(place - eye, axis=1), 0.05)
            motors = place[:, None] + hw.ARM_LENGTH * MOTORS @ rotations(turn)[:, :, :2].transpose(0, 2, 1) - eye
            sides = 0.8 * np.clip(motors @ (math.sin(yaw), -math.cos(yaw), 0.0) / far[:, None], -1.0, 1.0)
            near, order = np.minimum(1.0, hw.LOUD / far), np.argsort(far)[:HEARD]
        return [[int(k), round(float(near[k]), 4), sides[k].round(3).tolist(), rpm[k].round(1).tolist(),
                 speed[k].round(3).tolist(), round(float(scrapes[k]), 3), round(float(hits[k]), 3)] for k in order]

    def scores(self):
        """(of the flight each drone is on, so far; of its last one, or None before there is
        one; seconds until its time is up or the battery empty; what is left in the battery, 0 to 1;
        its volts; how far from its target, m; seconds of the flight with the next spot between the two lines).
        The average when there are many."""
        now, last, left, charge, volts, far, caught = (np.concatenate([poses[-1][k] for poses in self.poses])
                           for k in (-5, -4, -3, -2, -1, 12, 13))
        last = last[~np.isnan(last)]
        return float(now.mean()), float(last.mean()) if len(last) else None, float(left.mean()), float(charge.mean()), float(volts.mean()), float(far.mean()), float(caught.mean())

    def close(self):
        for line in self.lines:
            line.close()                        # they end by themselves when nobody listens
        for run in self.runs:
            try:
                run.wait(2.0)
            except subprocess.TimeoutExpired:
                run.kill()
                run.wait()


class PreviewWorker(QThread):
    frame_ready = Signal(QImage, QImage, object)    # the picture, the small one or an empty one, the scores
    status = Signal(str)                # why there is no picture
    flying = Signal(bool)               # whether the network has had any training

    def __init__(self, wishes: Wishes, camera, place, settings: dict, parent=None):
        super().__init__(parent)
        self.wishes, self.camera = wishes, camera
        self.place = place              # (room, start), may be replaced while running
        self.settings = settings        # the same
        self._again = False
        self.crew = self.room = self.light = None

    # ---- called from the app's thread ----------------------------------- #
    def restart(self):
        self._again = True

    def stop(self):
        """Ask the loop to end; the caller then waits for the thread."""
        self.requestInterruption()

    def state(self, seconds: float) -> bytes:
        """What the nice view draws next, that long after the last time: through the drone's
        camera or not, targets, lines, how many drones, the camera's place, yaw and pitch, the size of a target, paused or not, whether
        the target is where it hovers already, how much light there is from outside, of the sun and of the lamps, how far the
        lines in the drone's view are from its middle (0..1, 0 for none), where the red dot in it is; then
        for each drone its place, body to world, which propellers turn, its target, the spot after that and how bright its two lights are."""
        crew, room, wishes, light = self.crew, self.room, self.wishes, self.light
        if crew is None or room is None or light is None:
            return b""
        (place, turn, spinning, lamps), target, later, dots = crew.now()
        eye, _ = self.camera.move(min(seconds, 0.1), room)
        many = len(place)
        head = (wishes.through_lens, wishes.targets, wishes.lines, many, *eye,
                self.camera.yaw, self.camera.pitch, wishes.target_size, wishes.paused, self._faces_next(), *shown(light.now), self._lines(), *dots[0])
        each = np.column_stack((place, turn.reshape(many, 9), spinning, target, later, lamps))
        return np.concatenate((head, each.ravel())).astype("<f4").tobytes()

    def points(self):
        """The points (n, 3) of the 3D map to show, None for none. Another array each time they change."""
        crew = self.crew
        return crew.map if crew is not None and crew.many == 1 and self.wishes.points else None

    def heard(self):
        """What there is to hear now, see _Crew.heard; None for nothing."""
        crew, wishes, eye = self.crew, self.wishes, self.camera.eye
        if crew is None or wishes.paused or not wishes.visible or (eye is None and not wishes.through_lens):
            return None
        return crew.heard(None if wishes.through_lens else eye, self.camera.yaw)

    # ---- the thread ------------------------------------------------------ #
    def run(self):
        self.crew = self.next = self.view = None
        try:
            self._show()
        except Exception as exc:                # noqa: BLE001
            self.status.emit(f"Preview stopped: {exc}")
        finally:
            for crew in (self.crew, self.next):
                if crew is not None:
                    crew.close()
            if self.view is not None:
                self.view.close()
            self.crew = self.next = self.view = None

    def _job(self):
        """What should be flown now, for flyer.py, and by how many drones."""
        env = {**self.settings["env"], **self.wishes.rooms, "practise": 0}      # only the chosen stage
        if env["surroundings"] == "open":
            env["surroundings"] = "Workshop"
        show = self.wishes.show
        return (env["drones"] if show == "all" else 1), {
            "show": show, "place": self.place, "visible": self.wishes.visible, "nice": self.wishes.nice,
            "same_next": self.wishes.same_next, "lamps": self.wishes.lamps, "points": self.wishes.points and show != "all", "paused": self.wishes.paused,
            "settings": {**self.settings, "env": env}}

    def _fly(self):
        """Keep the right number of drones flying what they should."""
        many, job = self._job()
        latest = self.next or self.crew
        if latest is None or latest.many != many:
            if self.next is not None:
                self.next.close()
            self.next = _Crew(many, job)        # the others stay in view until these are up
        else:
            latest.ask(job)
        if self._again:
            self._again = False
            latest = self.next or self.crew
            latest.restart()
        for crew in (self.crew, self.next):
            if crew is not None:
                crew.hear()
                if crew.trained is not None and crew is (self.next or self.crew):
                    self.flying.emit(crew.trained)
                    crew.trained = None
        if self.next is not None and self.next.ready():
            old, self.crew, self.next = self.crew, self.next, None
            if old is not None:
                old.close()

    def _enter(self):
        """The room to draw, the same one the drones fly in, and its light."""
        env, seed = self._job()[1]["settings"]["env"], self.place[0]
        kind, shape = env["surroundings"], surroundings.shape(env)
        if self.room is None:
            from drone_nn.rooms import plan
            self.room = plan.make(kind, seed, **shape)
        elif self.room.key != (kind, seed, *shape.values()):
            self.room.make(kind, seed, **shape)
        how = self.room.key, env["room_light"], env["odd_light"]
        if self.light is None or self.light.how != how:
            rng = np.random.default_rng((seed, 77))     # the same light each time this room is shown
            self.light = RoomLight(choose(rng, *how[1:]), self.view.meet(self.room), bool(env["time_of_day"]), rng)
            self.light.how = how

    def _show(self):
        import mujoco

        from drone_nn.room_view import RoomView
        self.room = self.light = self.last_look = self.small = self.seen_at = None
        self._fly()                             # they start up while the pictures load
        self.model = mujoco.MjModel.from_xml_path(xml_path())
        self.view = RoomView(self.model)

        due = last = time.perf_counter()
        while not self.isInterruptionRequested():
            self._fly()
            if not self.wishes.visible or self.crew is None:
                self.msleep(20)
                due = last = time.perf_counter()
                continue
            self._enter()
            now = time.perf_counter()
            if not self.wishes.paused:
                self.light.step(min(now - last, 0.1))
            self.view.now = self.light.now
            for crew in (self.crew, self.next):
                if crew is not None:
                    crew.shine(self.light.now)
            self.frame_ready.emit(*self._draw(min(now - last, 0.1)), self.crew.scores())
            last = now

            due += FRAME
            wait = due - time.perf_counter()
            if wait > 0:
                time.sleep(wait)
            elif wait < -4 * FRAME:             # too far behind: carry on from here
                due = time.perf_counter()

    # ---- the picture -------------------------------------------------------- #
    def _draw(self, seconds):
        wishes, (drones, target, later, dots) = self.wishes, self.crew.now()
        many = len(target)
        place = drones[0][0].copy()
        if many == 1 and (self.seen_at is None or math.dist(place, self.seen_at) > 0.5):      # a new flight
            self.camera.find(place, self.room)
        self.seen_at = place
        self.view.wear(wishes.head)
        self.view.dye(wishes.colours)
        self.view.target_half, self.view.still = wishes.target_size / 2, wishes.paused
        marks = (colours(many) if many > 1 else None, target if wishes.targets else None, wishes.lines,
                 later if many == 1 else None)
        if wishes.nice:                         # drawn by the engine; state() moves the camera
            picture = QImage()
        else:
            eye, axes = self.camera.move(seconds, self.room)
            if wishes.through_lens:
                return self._through_lens(drones, marks, target, dots), QImage()
            width, height = wishes.size
            self.view.scatter(self.points(), place)
            picture = self._image(self.view.draw(self.room, drones, eye, axes, FOVY, width, height, *marks))
        if not wishes.mini:
            self.small = None
        elif self.small is None or time.perf_counter() >= self.small_due:   # as often as the real one
            self.small = self._through_lens(drones, marks, target, dots)
            self.small_due = time.perf_counter() + hw.EYE_SECONDS - FRAME / 2
        return picture, self.small or QImage()

    def _faces_next(self):
        """In the first stage it hovers and faces the next spot: the target needs no ring then."""
        return self.settings["env"]["stage"] == STAGES[0].key

    def _lines(self):
        return hw.eye_lines(self.settings["env"]["center_lines"]) if self.wishes.center else 0.0

    def _through_lens(self, drones, marks, target, dots):
        """What the real camera of the first drone would see, with what the network gets drawn on it: the two
        lines, if wanted, and a red dot for the next spot. Only for us, a ring where its target is."""
        m = self.model
        camera = m.camera("front").id
        (pos, rot, *_), body = drones, m.cam_bodyid[camera]
        eye = pos[0] + rot[0] @ (m.body_pos[body] + m.cam_pos[camera])
        axes = rot[0] @ m.cam_mat0[camera].reshape(3, 3)
        # How fast it turns, from how it was at the last picture: that slants and blurs this one.
        now, spin, seconds = time.perf_counter(), np.zeros(3), 1.0
        if self.last_look is not None:
            then, place, was, before = self.last_look
            seconds = max(now - then, 0.004)
            if seconds < 0.2 and np.linalg.norm(eye - place) < 0.3:     # else it is somewhere new
                turned = was.T @ axes
                spin = np.array((turned[2, 1] - turned[1, 2], turned[0, 2] - turned[2, 0], turned[1, 0] - turned[0, 1]))
                spin = before + 0.4 * (np.clip(spin / 2 / seconds, -20.0, 20.0) - before)
        self.last_look = now, eye, axes, spin
        picture = self.view.sense(self.room, drones, eye, axes, spin, seconds, *marks)
        if (points := self.points()) is not None and len(points):
            self._lay(picture, points, eye, axes)
        self._mark(picture, self._lines(), *(hw.eye_spot([axes.T @ (spots[0] - eye)])[0] for spots in (target, dots)),
                   ring=marks[1] is not None and not self._faces_next(), dot=marks[1] is not None)
        return self._image(picture)

    @staticmethod
    def _lay(picture, points, eye, axes):
        """The points of its 3D map over its camera's picture, but those that nearer ones hide."""
        from drone_nn.mapped import rainbow
        from drone_nn.room_view import MAP_BLUE
        high, wide, _ = picture.shape
        off = points - eye
        spot = hw.eye_spot(off @ axes)
        k = np.flatnonzero((np.abs(spot[:, 0]) < wide / high) & (np.abs(spot[:, 1]) < 1.0))     # nan is not
        x = ((spot[k, 0] * high + wide) / 2).astype(int).clip(0, wide - 2)
        y = ((1.0 - spot[k, 1]) * high / 2).astype(int).clip(0, high - 2)
        far = np.linalg.norm(off[k], axis=1)
        cell, nearest = y // 8 * wide + x // 8, np.full(high * wide, np.inf)
        np.minimum.at(nearest, cell, far)
        seen = far < 1.1 * nearest[cell] + 0.15
        x, y, colour = x[seen], y[seen], rainbow(far[seen] / MAP_BLUE)
        for a, b in ((0, 0), (0, 1), (1, 0), (1, 1)):
            picture[y + a, x + b, :3] = colour

    @staticmethod
    def _mark(picture, lines, target, later, ring, dot):
        """Draws them, seen through everything. target, later: where in the picture, see hardware.eye_spot."""
        side, wide = picture.shape[:2]
        middle, across = ((np.arange(many) + 0.5) * 2 / side - many / side for many in (side, wide))
        if lines:
            picture[:, np.abs(np.abs(across) - lines) < 1.5 / side] = (32, 32, 235, 255)

        def away(spot):                         # nan, so nowhere, for what is behind the drone
            return np.hypot(across[None, :] - spot[0], -middle[:, None] - spot[1]) * side / 2
        if ring:
            off = away(target)
            picture[(np.abs(off - 9.0) < 1.2) | (off < 2.0)] = (42, 138, 255, 255)
        if dot:
            picture[away(later) < hw.EYE_DOT * side / 2] = (32, 32, 235, 255)

    @staticmethod
    def _image(picture) -> QImage:
        """Of its own memory, safe to send across."""
        rows = np.ascontiguousarray(picture[::-1])      # as the graphics card gave it: no copy
        height, width, _ = rows.shape
        return QImage(rows.data, width, height, 4 * width, QImage.Format_RGB32).flipped(Qt.Vertical)
