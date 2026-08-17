"""Compatibility alias for :mod:`dm_gripper.adapters.dm_motor.sdk`."""

import sys

from dm_gripper.adapters.dm_motor import sdk as _implementation

sys.modules[__name__] = _implementation
