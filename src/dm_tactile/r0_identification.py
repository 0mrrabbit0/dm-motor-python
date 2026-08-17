"""Compatibility alias for R0 identification algorithms."""

import sys
from dm_gripper.domain.identification import r0 as _implementation
sys.modules[__name__] = _implementation
