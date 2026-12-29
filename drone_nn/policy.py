"""The pilot network: separate tanh networks for the motors and the value estimate.

What the drone's distance sensors see, 64 distances for each picture, is first boiled down to a few numbers. The
pictures around the drone share that part, since what it means to come close is the same on every side.
The camera's picture goes through image layers of its own first.

Beside the two main layers sits a memory: numbers it keeps from one decision to the next,
blank at the start of a flight. Whoever flies the network holds them, see ``Pilot.blank``.
"""

from __future__ import annotations

import torch
from torch import nn
from torch.distributions import Normal

from .flight import ACT_DIM, DEPTH_FROM, LIT, NEXT_FROM, OBS_DIM, PLAIN_FROM
from .hardware import DEPTHS, DEPTH_SIDE, EYE_COLOUR, EYE_LAYERS, EYE_SIDE, EYE_WIDE

HIDDEN = 128
GIST = 16                   # numbers kept from each picture of distances
ZONES = DEPTH_SIDE ** 2
WORDS = {"up": "above", "down": "below"}
OTHERS = [side for side in DEPTHS if side in WORDS]     # pictures not from around it, always the last ones
AROUND = len(DEPTHS) - len(OTHERS)
VIEW = 64                   # numbers kept from the camera's picture
SHOWN = 3 if EYE_COLOUR else 1          # of its layers are the picture; in the others 0 is nothing
MEMORY = 64                 # numbers remembered during a flight


def _layer(n_in, n_out, gain):
    layer = nn.Linear(n_in, n_out)
    nn.init.orthogonal_(layer.weight, gain)
    nn.init.zeros_(layer.bias)
    return layer


def _eye():
    """The image layers: (n, EYE_LAYERS, EYE_SIDE, EYE_WIDE), the picture, what is drawn on it and how far the
    3D map says it all is (see hardware.eye_marked), to VIEW numbers."""
    g = 2 ** 0.5
    layers = [nn.Conv2d(EYE_LAYERS, 16, 8, 4), nn.ReLU(), nn.Conv2d(16, 32, 4, 2), nn.ReLU(),
              nn.Conv2d(32, 32, 3, 1), nn.ReLU(), nn.Flatten()]
    for layer in layers[::2][:3]:
        nn.init.orthogonal_(layer.weight, g)
        nn.init.zeros_(layer.bias)
    with torch.no_grad():
        size = nn.Sequential(*layers)(torch.zeros(1, EYE_LAYERS, EYE_SIDE, EYE_WIDE)).shape[1]
    return nn.Sequential(*layers, _layer(size, VIEW, g), nn.Tanh())


class _Net(nn.Module):
    def __init__(self, n_out, out_gain):
        super().__init__()
        g = 2 ** 0.5
        self.around = _layer(ZONES, GIST, g)
        for side in OTHERS:
            setattr(self, WORDS[side], _layer(ZONES, GIST, g))
        self.eye = _eye()
        self.first = _layer(DEPTH_FROM + len(DEPTHS) * GIST + VIEW, HIDDEN, g)
        self.memory = nn.LSTM(HIDDEN, MEMORY, batch_first=True)
        for name, weight in self.memory.named_parameters():
            nn.init.zeros_(weight) if "bias" in name else nn.init.orthogonal_(weight)
        with torch.no_grad():                   # to begin with, it tends to keep what it has
            self.memory.bias_ih_l0[MEMORY:2 * MEMORY] = 1.0
        self.second = _layer(HIDDEN + MEMORY, HIDDEN, g)
        self.last = _layer(HIDDEN, n_out, out_gain)

    def forward(self, obs, pictures, memory, flown, view=None):
        """Stretches of flight, all at once. ``flown`` (stretches, length) says which moments
        are real; ``obs`` and ``pictures`` hold just those, stretch by stretch. ``memory``
        (stretches, 2, MEMORY) is what it remembers at the start of each. Returns an output
        per moment, and what it remembers at the end. ``view``: the picture's summary, when
        it is already known."""
        depths = obs[:, DEPTH_FROM:].unflatten(-1, (len(DEPTHS), ZONES))
        gist = torch.cat([self.around(depths[:, :AROUND]).flatten(-2),
                          *(getattr(self, WORDS[side])(depths[:, AROUND + k]) for k, side in enumerate(OTHERS))], -1)
        if view is None:
            view = self.see(pictures)
        x = torch.tanh(self.first(torch.cat([obs[:, :DEPTH_FROM], torch.tanh(gist), view], -1)))
        stretches = x.new_zeros(*flown.shape, HIDDEN)
        stretches[flown] = x
        kept = [part.contiguous() for part in memory.transpose(0, 1).unsqueeze(1)]
        recalled, kept = self.memory(stretches, tuple(kept))
        x = torch.tanh(self.second(torch.cat([x, recalled[flown]], -1)))
        return self.last(x), torch.cat(kept).transpose(0, 1)

    def see(self, pictures):
        """The image layers alone."""
        dark = torch.tensor([1.0] * SHOWN + [0.0] * (EYE_LAYERS - SHOWN), device=pictures.device).view(-1, 1, 1)
        return self.eye(pictures.float() / 127.5 - dark)


OLDER = {OBS_DIM - 4: (*range(NEXT_FROM, NEXT_FROM + 3), LIT),     # numbers it takes: those it was not told yet
         OBS_DIM - 1: (LIT,)}


def fitted(saved):
    """A checkpoint from before the network was told the next spot, or that its lights are on, or saw what is drawn on
    its picture, made to fit: all it learned stays, and what is new does nothing until it learns to use it."""
    return _with_marks(_with_numbers(saved))


def _changed(saved, names, change):
    """The checkpoint with these weights changed, and what the optimizer keeps for each."""
    out = {**saved, "model": {**saved["model"], **{name: change(saved["model"][name]) for name in names}}}
    if "optimizer" in saved:
        order = [name for name, _ in Pilot().named_parameters()]
        state = dict(saved["optimizer"]["state"])
        for k in (order.index(name) for name in names):
            if k in state:
                state[k] = {key: change(value) if value.ndim > 1 else value for key, value in state[k].items()}
        out["optimizer"] = {**saved["optimizer"], "state": state}
    return out


def _with_marks(saved):
    names = ("actor.eye.0.weight", "critic.eye.0.weight")
    layers = saved["model"][names[0]].shape[1]
    if layers == EYE_LAYERS:
        return saved
    if (layers, EYE_LAYERS) != (1, 2):
        raise ValueError(f"the saved network is for another camera: its picture has {layers} layers, not {EYE_LAYERS}")
    return _changed(saved, names, lambda weight: torch.cat([weight, torch.zeros_like(weight)], 1))


def _with_numbers(saved):
    model = saved["model"]
    old = model["obs_mean"].shape[0]
    if old == OBS_DIM:
        return saved
    if old not in OLDER:
        raise ValueError(f"the saved network is for another drone: it takes {old} numbers, not {OBS_DIM}")

    def widened(weight, value=0.0):
        for k in OLDER[old]:
            weight = torch.cat([weight[..., :k], weight.new_full((*weight.shape[:-1], 1), value), weight[..., k:]], -1)
        return weight

    model = {**model, "obs_mean": widened(model["obs_mean"]), "obs_var": widened(model["obs_var"], 1.0)}
    return _changed({**saved, "model": model}, ("actor.first.weight", "critic.first.weight"), widened)


class Pilot(nn.Module):
    """Gaussian policy + value. Observations are normalised with running statistics
    kept as buffers, so they are saved with the weights. The statistics only change in
    ``update_norm`` (after an update), so the probabilities stored while flying match
    the ones recomputed while learning."""

    def __init__(self):
        super().__init__()
        self.actor = _Net(ACT_DIM, 0.01)
        self.critic = _Net(1, 1.0)
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -1.2))
        self.register_buffer("obs_mean", torch.zeros(OBS_DIM))
        self.register_buffer("obs_var", torch.ones(OBS_DIM))
        self.register_buffer("obs_count", torch.tensor(0.0, dtype=torch.float64))

    def _norm(self, obs):
        scaled = ((obs - self.obs_mean) / (self.obs_var + 1e-4).sqrt()).clamp(-10, 10)
        # Distances are already 0..1 and stay as they are: in an empty world they hardly
        # vary, so scaling them would blow up the first readings of an obstacle.
        return torch.cat([scaled[..., :PLAIN_FROM], obs[..., PLAIN_FROM:]], dim=-1)

    def blank(self, n: int):
        """What ``n`` drones remember at the start of a flight: nothing. For each, the
        motors' network first, then the value's."""
        return self.log_std.new_zeros(n, 4, MEMORY)

    def _motors(self, mean):
        """The motor distribution. Samples are used unclipped for probabilities; the
        simulation clips them when it applies them."""
        mean = torch.tanh(mean)
        return Normal(mean, self.log_std.clamp(-3.0, 0.0).exp().expand_as(mean))

    @staticmethod
    def _now(obs):
        return torch.ones(len(obs), 1, dtype=torch.bool, device=obs.device)

    def best_action(self, obs, view, memory):
        """(action, new memory) without exploring. ``view``: ``actor.see`` of the pictures."""
        out, kept = self.actor(self._norm(obs), None, memory[:, :2], self._now(obs), view)
        return torch.tanh(out), torch.cat([kept, memory[:, 2:]], 1)

    def step(self, obs, pictures, memory):
        """One moment of every drone: (motor distribution, value, new memory)."""
        obs, now = self._norm(obs), self._now(obs)
        mean, motors = self.actor(obs, pictures, memory[:, :2], now)
        value, worth = self.critic(obs, pictures, memory[:, 2:], now)
        return self._motors(mean), value.squeeze(-1), torch.cat([motors, worth], 1)

    def value(self, obs, pictures, memory):
        return self.critic(self._norm(obs), pictures, memory[:, 2:], self._now(obs))[0].squeeze(-1)

    def replay(self, obs, pictures, memory, flown):
        """Stretches of flight again, to learn from: (motor distribution, value) per moment."""
        obs = self._norm(obs)
        return (self._motors(self.actor(obs, pictures, memory[:, :2], flown)[0]),
                self.critic(obs, pictures, memory[:, 2:], flown)[0].squeeze(-1))

    @torch.no_grad()
    def update_norm(self, obs):
        """Fold a batch of raw observations into the running mean and variance."""
        n = float(obs.shape[0])
        mean, var = obs.mean(0), obs.var(0, unbiased=False)
        old = float(self.obs_count)
        total = old + n
        delta = mean - self.obs_mean
        spread = self.obs_var * (old / total) + var * (n / total) \
            + delta ** 2 * (old * n / total ** 2)
        self.obs_mean += delta * (n / total)
        self.obs_var.copy_(spread)
        self.obs_count.fill_(total)
