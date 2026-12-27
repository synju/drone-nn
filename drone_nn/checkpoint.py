"""Saving and loading latest.pt and best.pt (always written whole, then swapped in)."""

from __future__ import annotations

import os

import torch


def save(path: str, ckpt: dict) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    torch.save(ckpt, tmp)
    os.replace(tmp, path)


def load(path: str) -> dict | None:
    """The checkpoint on the CPU, or None when there is no file."""
    if not os.path.exists(path):
        return None
    return torch.load(path, map_location="cpu", weights_only=True)
