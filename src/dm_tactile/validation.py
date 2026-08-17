"""Compatibility alias for tactile frame validation."""

import sys
from dm_gripper.adapters.tactile import validation as _implementation
sys.modules[__name__] = _implementation
