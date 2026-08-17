"""Compatibility alias for tactile synchronization."""

import sys
from dm_gripper.application import synchronization as _implementation
sys.modules[__name__] = _implementation
