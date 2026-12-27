"""Trainer process, started by the app's play button.

Prints one JSON object per line on stdout. SIGTERM saves latest.pt and exits.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))

from drone_nn.config import merge_settings              # noqa: E402


def emit(obj: dict) -> None:
    sys.stdout.write(json.dumps(obj) + "\n")
    sys.stdout.flush()


def main() -> int:
    parser = argparse.ArgumentParser(description="drone-nn flight trainer")
    parser.add_argument("--settings", default="{}", help="settings as JSON")
    settings = merge_settings(json.loads(parser.parse_args().settings))

    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))

    trainer = None
    try:
        import torch
        torch.set_num_threads(4)            # the network is small; more only spins
        from drone_nn.trainer import Trainer
        trainer = Trainer(settings)
        trainer.run(emit, lambda: bool(stop))
        return 0
    except BrokenPipeError:                 # the app is gone: just save
        return 1
    except Exception as exc:                # noqa: BLE001
        emit({"status": f"Training stopped: {exc}", "fatal": True})
        raise                               # the traceback goes to stderr
    finally:
        if trainer is not None:
            trainer.save_latest()


if __name__ == "__main__":
    raise SystemExit(main())
