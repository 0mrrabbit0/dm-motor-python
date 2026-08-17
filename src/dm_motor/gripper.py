"""Compatibility alias for :mod:`dm_gripper.adapters.dm_motor.controller`."""

import sys

from dm_gripper.adapters.dm_motor import controller as _implementation

sys.modules[__name__] = _implementation
