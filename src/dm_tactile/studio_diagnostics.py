"""Source-checkout compatibility alias for Studio diagnostics."""

from pathlib import Path
import sys

_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
if str(_REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPOSITORY_ROOT))

from apps.tactile_studio.backend.dm_gripper_studio import diagnostics as _implementation
sys.modules[__name__] = _implementation
