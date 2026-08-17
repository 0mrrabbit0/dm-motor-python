"""Compatibility alias for the continuous tactile controller."""

import sys
from dm_gripper.domain.control import continuous as _implementation
sys.modules[__name__] = _implementation
