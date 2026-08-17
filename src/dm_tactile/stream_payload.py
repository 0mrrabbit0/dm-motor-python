"""Compatibility alias for tactile stream payload encoding."""

import sys
from dm_gripper.presentation import stream_payload as _implementation
sys.modules[__name__] = _implementation
