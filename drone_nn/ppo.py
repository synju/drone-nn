"""PPO maths: advantage estimation and the clipped losses (from xmen-nn's ppo.py)."""

from __future__ import annotations

import numpy as np
import torch


def compute_gae(rewards, values, terminated, truncated, final_values, last_values,
                gamma: float, gae_lambda: float):
    """Advantages and returns over a (T, n) grid, one column per drone.

    A crash bootstraps 0. Running out of time bootstraps ``final_values`` (the value of
    the last observation before the restart). Both cut the chain, so nothing leaks from
    one flight into the previous one."""
    T, n = rewards.shape
    adv = np.zeros((T, n), dtype=np.float32)
    running = np.zeros(n)
    for t in reversed(range(T)):
        ahead = values[t + 1] if t + 1 < T else last_values
        ahead = np.where(truncated[t], final_values[t], ahead)
        ahead = np.where(terminated[t], 0.0, ahead)
        flying = ~(terminated[t] | truncated[t])
        delta = rewards[t] + gamma * ahead - values[t]
        running = delta + gamma * gae_lambda * flying * running
        adv[t] = running
    return adv, (adv + values).astype(np.float32)


def ppo_losses(new_logp, old_logp, adv, new_value, ret, entropy, ppo: dict):
    """(policy loss, value loss) for one flat minibatch."""
    ratio = (new_logp - old_logp).exp()
    adv = (adv - adv.mean()) / (adv.std() + 1e-8)
    clip = ppo["clip_coef"]
    policy = torch.max(-adv * ratio,
                       -adv * ratio.clamp(1 - clip, 1 + clip)).mean()
    policy = policy - ppo["ent_coef"] * entropy.mean()
    value = ppo["vf_coef"] * 0.5 * ((new_value - ret) ** 2).mean()
    return policy, value
