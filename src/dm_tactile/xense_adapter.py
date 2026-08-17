"""Compatibility alias for the Xense hardware adapter."""

import sys
from dm_gripper.adapters.xense import sensor as _implementation
sys.modules[__name__] = _implementation
