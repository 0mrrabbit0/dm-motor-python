"""Compatibility alias for :mod:`dm_gripper.domain.errors`."""

import sys
from dm_gripper.domain import errors as _implementation
sys.modules[__name__] = _implementation
