"""Compatibility alias for :mod:`dm_gripper.adapters.dm_motor.friction`."""

import sys

from dm_gripper.adapters.dm_motor import friction as _implementation

sys.modules[__name__] = _implementation
