"""Back up, restore and delete the saved models. No torch, so the app can use it.

A backup is a folder models/backups/<name>/ holding latest.pt and best.pt.
"""

from __future__ import annotations

import datetime
import os
import shutil

from .config import BACKUPS_DIR, FLIGHT_DIR, LATEST_PATH

FILES = ("latest.pt", "best.pt")


def backup(suffix: str = "", files=FILES) -> str | None:
    """Copy the current models to a new dated folder; None when there are none."""
    present = [f for f in files if os.path.exists(os.path.join(FLIGHT_DIR, f))]
    if not present:
        return None
    base = os.path.join(BACKUPS_DIR, datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
                        + suffix)
    dest, i = base, 1
    while os.path.exists(dest):
        dest, i = f"{base}-{i}", i + 1
    os.makedirs(dest)
    for f in present:
        shutil.copy2(os.path.join(FLIGHT_DIR, f), dest)
    return dest


def list_backups() -> list[str]:
    """Backup names, newest first."""
    if not os.path.isdir(BACKUPS_DIR):
        return []
    dirs = [d for d in os.listdir(BACKUPS_DIR)
            if os.path.isdir(os.path.join(BACKUPS_DIR, d))]
    return sorted(dirs, key=lambda d: os.path.getmtime(os.path.join(BACKUPS_DIR, d)),
                  reverse=True)


def restore(name: str) -> tuple[int, str | None]:
    """Put a backup's models back, after backing up the current ones. Returns (files
    restored, folder the current ones went to)."""
    src = os.path.join(BACKUPS_DIR, name)
    found = [f for f in FILES if os.path.exists(os.path.join(src, f))]
    if not found:
        return 0, None
    saved = backup("-before-restore")
    os.makedirs(FLIGHT_DIR, exist_ok=True)
    for f in found:
        shutil.copy2(os.path.join(src, f), os.path.join(FLIGHT_DIR, f))
    return len(found), saved


def delete_latest() -> bool:
    try:
        os.remove(LATEST_PATH)
        return True
    except OSError:
        return False
