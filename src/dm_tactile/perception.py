"""Compatibility alias for tactile observation processing."""

import sys
from dm_gripper.domain.control import perception as _implementation
sys.modules[__name__] = _implementation
