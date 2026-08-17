"""Compatibility alias for the mock tactile adapter."""

import sys
from dm_gripper.adapters.tactile import mock as _implementation
sys.modules[__name__] = _implementation
