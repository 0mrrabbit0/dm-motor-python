"""Compatibility alias for the local tactile stream."""

import sys
from dm_gripper.application import live_stream as _implementation
sys.modules[__name__] = _implementation
