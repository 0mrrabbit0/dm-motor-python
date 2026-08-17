"""Compatibility alias for :mod:`dm_gripper.domain.control_models`."""

import sys
from dm_gripper.domain import control_models as _implementation
sys.modules[__name__] = _implementation
