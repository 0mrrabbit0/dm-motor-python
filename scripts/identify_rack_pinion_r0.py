#!/usr/bin/env python3
"""Compatibility launcher for the product R0 identification command."""

import sys
from pathlib import Path

_SOURCE = str(Path(__file__).resolve().parents[1] / "src")
sys.path[:] = [entry for entry in sys.path if entry != _SOURCE]
sys.path.insert(0, _SOURCE)

from dm_gripper.runtime.r0_identification import *  # noqa: F403
from dm_gripper.runtime.r0_identification import main


if __name__ == "__main__":
    main()
