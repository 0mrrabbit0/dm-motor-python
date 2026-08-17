"""Compatibility alias for tactile recording."""

import sys
from dm_gripper.application import recording as _implementation
sys.modules[__name__] = _implementation
