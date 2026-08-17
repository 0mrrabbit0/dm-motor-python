"""Compatibility alias for tactile source protocols."""

import sys
from dm_gripper.ports import tactile as _implementation
sys.modules[__name__] = _implementation
