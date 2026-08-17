#!/usr/bin/env python3
"""Compatibility launcher for ``dm-gripper-check-environment``."""

import sys
from pathlib import Path

_SOURCE = str(Path(__file__).resolve().parents[1] / "src")
sys.path.insert(0, _SOURCE)

from dm_gripper.cli.check_environment import main


if __name__ == "__main__":
    raise SystemExit(main())
