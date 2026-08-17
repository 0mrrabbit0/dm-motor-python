"""Compatibility launcher for the unified SDK wheel build.

The basic and tactile deliveries now use the same SDK artifact. Their profiles
only select runtime dependencies, examples, documentation, and environment
checks.
"""

from __future__ import annotations

import runpy
from pathlib import Path


runpy.run_path(str(Path(__file__).with_name("setup.py")), run_name="__main__")
