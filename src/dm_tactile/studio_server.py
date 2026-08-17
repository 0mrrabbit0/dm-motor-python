"""Source-checkout compatibility alias for the Tactile Studio backend."""

from pathlib import Path
import sys

# A Python file launched from ``examples/`` does not automatically put the
# repository root on sys.path.  The Studio is intentionally outside the SDK
# package, so expose it only for a source checkout through this compatibility
# module.
_REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
if str(_REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPOSITORY_ROOT))

from apps.tactile_studio.backend.dm_gripper_studio import server as _implementation
sys.modules[__name__] = _implementation
