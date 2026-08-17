"""Compatibility alias for tactile grasp orchestration."""

import sys
from dm_gripper.application import grasp_service as _implementation
sys.modules[__name__] = _implementation
