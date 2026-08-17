"""Compatibility alias for the direct-force controller."""

import sys
from dm_gripper.domain.control import direct_force as _implementation
sys.modules[__name__] = _implementation
