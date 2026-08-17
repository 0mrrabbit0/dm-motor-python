"""Compatibility alias for tactile visualization."""

import sys
from dm_gripper.presentation import visualization as _implementation
sys.modules[__name__] = _implementation
