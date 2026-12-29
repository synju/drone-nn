"""The training loop: fly, learn, report, save."""

from __future__ import annotations

import json
import os
import time
from collections import deque

import numpy as np
import torch

from . import checkpoint, config
from .flight import ACT_DIM, OBS_DIM, FlightEnv
from .model_backup import backup
from .policy import Pilot, fitted
from .ppo import compute_gae, ppo_losses
from .stages import KEYS, STAGES

SAVE_SECONDS = 30
STRETCH = 64                # decisions in a row that memory is learned over


def stretches(ended):
    """Cuts a (T, n) grid of flying into pieces of at most STRETCH decisions, none across
    the end of a flight. Returns (pieces, STRETCH) numbers into the flattened grid, -1 where
    a piece is shorter."""
    T, n = ended.shape
    pieces = []
    for i in range(n):
        stops = [*(np.flatnonzero(ended[:, i]) + 1), T]
        start = 0
        for stop in stops:
            for first in range(start, stop, STRETCH):
                many = min(STRETCH, stop - first)
                piece = np.full(STRETCH, -1)
                piece[:many] = np.arange(first, first + many) * n + i
                pieces.append(piece)
            start = max(start, stop)
    return np.array(pieces)


class Trainer:
    def __init__(self, settings: dict):
        self.settings = settings
        env = settings["env"]
        self.device = torch.device(settings["ppo"]["device"])
        self.control_hz = env["control_hz"]         # fixed until the next start
        self.env = FlightEnv(env["drones"], self.control_hz, settings)
        self.pilot = Pilot().to(self.device)
        self.optimizer = torch.optim.Adam(self.pilot.parameters(),
                                          lr=settings["ppo"]["lr"], eps=1e-5)
        self.actor_params = [*self.pilot.actor.parameters(), self.pilot.log_std]
        self.critic_params = list(self.pilot.critic.parameters())

        self.updates = self.flights = 0
        self.recent = deque(maxlen=config.BEST_WINDOW)      # finished flights
        self.pace = deque()                                 # (time, flights) last minute
        self.best = None                                    # {"targets", "crashes", "between", "worth"}
        self.best_is_other_task = False
        self._live_mtime = None
        self._resume()
        self.obs = self.env.observe()
        self.memory = self.pilot.blank(self.env.n)

    # ---- saving and resuming -------------------------------------------- #
    def _task(self) -> str:
        """The task the drones fly now, to tell whether two bests compare."""
        env = {**self.settings["env"], "control_hz": self.control_hz}
        return json.dumps(["next spot between the lines", self._centers() and env["center_lines"],
                           *(env[k] for k in config.TASK_KEYS),
                           self.settings["stages"][env["stage"]]["env"]])

    def _centers(self) -> bool:
        """Whether this stage is about keeping the next spot between the lines at all."""
        values = self.settings["stages"][self.settings["env"]["stage"]]["rewards"]
        return values["center"] > 0 or values["off_center"] > 0

    def _resume(self):
        latest = checkpoint.load(config.latest_path())
        if latest:
            if fitted(latest) is not latest:        # from an older version: keep it as it was
                backup("-before-new-inputs")
                latest = fitted(latest)
            self.pilot.load_state_dict(latest["model"])
            self.optimizer.load_state_dict(latest["optimizer"])
            self._set_lr()                      # the saved optimizer brings its old one
            self.updates, self.flights = latest["updates"], latest["flights"]
        self._load_best()

    def _set_lr(self):
        for group in self.optimizer.param_groups:
            group["lr"] = self.settings["ppo"]["lr"]

    def _load_best(self):
        """The best to beat, when it was flown under the current task."""
        best = checkpoint.load(config.best_path())
        self.best = best["best"] if best and best["task"] == self._task() else None
        self.best_is_other_task = best is not None and self.best is None

    def _checkpoint(self) -> dict:
        return {"model": self.pilot.state_dict(), "updates": self.updates,
                "flights": self.flights, "control_hz": self.control_hz,
                "task": self._task()}

    def save_latest(self):
        if not all(p.isfinite().all() for p in self.pilot.parameters()):
            raise RuntimeError("the network broke down (not a number); latest.pt kept")
        checkpoint.save(config.latest_path(), {**self._checkpoint(),
                                             "optimizer": self.optimizer.state_dict()})

    def _maybe_save_best(self):
        """Best = most targets per flight over a full window, then fewest crashes. Targets count for
        up to double: that is with the next spot between the lines for the whole flight."""
        if len(self.recent) < config.BEST_WINDOW:
            return
        now = self._averages()
        if now["targets"] <= 0:
            return
        worth = now["targets"] * (1.0 + (now["between"] if self._centers() else 0.0))
        if self.best and (worth, -now["crashes"]) <= (self.best["worth"], -self.best["crashes"]):
            return
        if self.best_is_other_task:         # keep the best of the previous task
            backup("-old-best", files=("best.pt",))
            self.best_is_other_task = False
        self.best = {"targets": now["targets"], "crashes": now["crashes"],
                     "between": now["between"], "worth": worth}
        checkpoint.save(config.best_path(), {**self._checkpoint(), "best": self.best})

    # ---- live settings --------------------------------------------------- #
    def _apply_live(self):
        """Apply the app's current settings if the live file changed. The number of
        drones, control rate and device stay as they were at the start."""
        try:
            mtime = os.stat(config.live_path()).st_mtime_ns
            if mtime == self._live_mtime:
                return
            with open(config.live_path()) as f:
                new = config.merge_settings(json.load(f))
        except (OSError, ValueError):
            return
        self._live_mtime = mtime
        old_task = self._task()
        self.settings = new
        self.env.apply(new)
        self._set_lr()
        if self._task() != old_task:
            self.recent.clear()
            self._load_best()

    # ---- flying ---------------------------------------------------------- #
    def _tensor(self, array):
        return torch.as_tensor(array, dtype=torch.float32, device=self.device)

    def _pictures(self, array):
        """As it is, not made into decimals."""
        return torch.tensor(array, device=self.device)      # a copy: the drones reuse theirs

    @torch.no_grad()
    def _collect(self, should_stop) -> dict | None:
        """Fly one rollout; None when asked to stop part way."""
        T, n = self.settings["ppo"]["rollout"], self.env.n
        buf = {"obs": np.zeros((T, n, OBS_DIM), np.float32),
               "pictures": np.zeros((T, *self.env.pictures.shape), np.uint8),
               "memory": torch.zeros((T, *self.memory.shape), device=self.device),
               "actions": np.zeros((T, n, ACT_DIM), np.float32),
               "logp": np.zeros((T, n), np.float32),
               "values": np.zeros((T, n), np.float32),
               "rewards": np.zeros((T, n), np.float32),
               "terminated": np.zeros((T, n), bool),
               "truncated": np.zeros((T, n), bool),
               "final_values": np.zeros((T, n), np.float32)}
        for t in range(T):
            if should_stop():
                return None
            obs = self._tensor(self.obs)
            pictures = self._pictures(self.env.pictures)
            buf["memory"][t] = self.memory
            dist, value, self.memory = self.pilot.step(obs, pictures, self.memory)
            action = dist.sample()                  # stored unclipped, see Pilot._motors
            buf["obs"][t], buf["pictures"][t] = self.obs, self.env.pictures
            buf["actions"][t] = action.cpu().numpy()
            buf["logp"][t] = dist.log_prob(action).sum(-1).cpu().numpy()
            buf["values"][t] = value.cpu().numpy()
            self.obs, reward, term, trunc, final_obs, done = self.env.step(
                buf["actions"][t])
            buf["rewards"][t], buf["terminated"][t] = reward, term
            buf["truncated"][t] = trunc
            if trunc.any():
                buf["final_values"][t] = self.pilot.value(
                    self._tensor(final_obs),
                    self._pictures(self.env.final_pictures), self.memory).cpu().numpy()
            self.memory[self._pictures(term | trunc)] = 0.0     # a new flight
            chosen = KEYS.index(self.settings["env"]["stage"])  # not the practice flights
            self.recent.extend(f for f in done if f["stage"] == chosen)
            self.flights += len(done)
        buf["last_values"] = self.pilot.value(
            self._tensor(self.obs), self._pictures(self.env.pictures),
            self.memory).cpu().numpy()
        return buf

    # ---- learning -------------------------------------------------------- #
    def _learn(self, buf: dict):
        ppo = self.settings["ppo"]
        adv, ret = compute_gae(
            buf["rewards"], buf["values"], buf["terminated"], buf["truncated"],
            buf["final_values"], buf["last_values"], ppo["gamma"], ppo["gae_lambda"])
        obs = self._tensor(buf["obs"].reshape(-1, OBS_DIM))
        pictures = self._pictures(buf["pictures"].reshape(-1, *self.env.pictures.shape[1:]))
        actions = self._tensor(buf["actions"].reshape(-1, ACT_DIM))
        old_logp = self._tensor(buf["logp"].reshape(-1))
        adv, ret = self._tensor(adv.reshape(-1)), self._tensor(ret.reshape(-1))

        pieces = torch.as_tensor(stretches(buf["terminated"] | buf["truncated"]),
                                 device=self.device)
        # What it remembered at the start of each.
        memory = buf["memory"].flatten(0, 1)[pieces[:, 0]]

        for _ in range(ppo["update_epochs"]):
            order = torch.randperm(len(pieces), device=self.device)
            for some in order.chunk(ppo["minibatches"]):
                flown = pieces[some] >= 0
                pick = pieces[some][flown]
                if len(pick) < 2:                   # too few to normalise
                    continue
                dist, value = self.pilot.replay(obs[pick], pictures[pick], memory[some], flown)
                policy_loss, value_loss = ppo_losses(
                    dist.log_prob(actions[pick]).sum(-1), old_logp[pick], adv[pick],
                    value, ret[pick], dist.entropy().sum(-1), ppo)
                self.optimizer.zero_grad()
                (policy_loss + value_loss).backward()
                # Clipped apart, so large value errors do not shrink the motor updates.
                for params in (self.actor_params, self.critic_params):
                    torch.nn.utils.clip_grad_norm_(params, ppo["max_grad_norm"])
                self.optimizer.step()
        self.pilot.update_norm(obs)
        self.updates += 1

    # ---- reporting -------------------------------------------------------- #
    def _averages(self) -> dict:
        def mean(key):
            return float(np.mean([f[key] for f in self.recent]))
        return {"targets": mean("targets"), "crashes": mean("crashed"),
                "distance": mean("distance"), "seconds": mean("seconds"),
                "score": mean("score"), "between": mean("between")}

    def _status(self) -> str:
        chosen = KEYS.index(self.settings["env"]["stage"])
        return (f"Training - {self.env.n} drones - stage {chosen + 1}: "
                f"{STAGES[chosen].name}")

    def _report(self) -> dict:
        now = time.monotonic()
        self.pace.append((now, self.flights))
        while len(self.pace) > 2 and now - self.pace[1][0] > 60:
            self.pace.popleft()
        out = {"updates": self.updates, "flights": self.flights, "best": self.best,
               "status": self._status()}
        t0, f0 = self.pace[0]
        if now > t0:
            out["per_minute"] = 60.0 * (self.flights - f0) / (now - t0)
        if self.recent:
            out.update(self._averages())
        return out

    def run(self, emit, should_stop):
        """Train until asked to stop. The caller saves latest.pt afterwards."""
        emit({"status": self._status(), "updates": self.updates,
              "flights": self.flights, "best": self.best})
        saved = time.monotonic()
        self.pace.append((saved, self.flights))
        while not should_stop():
            self._apply_live()
            buf = self._collect(should_stop)
            if buf is None:
                break
            self._maybe_save_best()         # before learning: these weights flew it
            self._learn(buf)
            emit(self._report())
            if time.monotonic() - saved > SAVE_SECONDS:
                self.save_latest()
                saved = time.monotonic()
