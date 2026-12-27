"""Which program makes the rooms: our own engine's, or Blender when a model has changed.

Both take one line of JSON for each room and tell how far they are in lines that begin with @, see
~/Projects/engine/maker/room_maker.cpp and asset-library/live.py. Only Blender can save changed models again.
"""

from __future__ import annotations

import os
import shutil
import sys

from PySide6.QtCore import QProcess, QProcessEnvironment

from .room_view import LIBRARY

OWN = LIBRARY.parent / "engine" / "maker" / "build" / "room_maker"


def command() -> list[str]:
    if str(LIBRARY) not in sys.path:
        sys.path.append(str(LIBRARY))
    import pack
    if OWN.exists() and pack.current():
        return [str(OWN), str(LIBRARY / "parts")]
    return [shutil.which("blender") or os.path.expanduser("~/.local/bin/blender"),
            "-b", "--factory-startup", "-P", str(LIBRARY / "live.py")]


def start(process: QProcess, asked: list[str]):
    """With half of the processor, and after everything else: one may be flying meanwhile."""
    around = QProcessEnvironment.systemEnvironment()
    around.insert("OMP_NUM_THREADS", str(max(2, (os.cpu_count() or 4) // 2)))
    process.setProcessEnvironment(around)
    process.start("nice", ["-n", "15", *asked])
