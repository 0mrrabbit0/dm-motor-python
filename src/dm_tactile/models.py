"""Compatibility alias for :mod:`dm_gripper.domain.tactile_models`."""

import sys
from dm_gripper.domain import tactile_models as _implementation
sys.modules[__name__] = _implementation
