import importlib.util
import os
import subprocess
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parent.parent
SPEC = importlib.util.spec_from_file_location(
    "tactile_viewer_launcher",
    ROOT / "examples/07_tactile_viewer.py",
)
assert SPEC is not None and SPEC.loader is not None
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class TactileViewerLauncherTests(unittest.TestCase):
    def test_desktop_launcher_defers_abi_bound_hardware_imports(self):
        self.assertFalse(hasattr(MODULE, "cv2"))
        self.assertFalse(hasattr(MODULE, "TactileOutput"))

    def test_backend_python_probe_skips_incompatible_interpreter(self):
        incompatible = Path("/runtime/python3.13")
        compatible = Path("/runtime/python3.10")
        results = (
            subprocess.CompletedProcess(
                args=(),
                returncode=1,
                stdout="",
                stderr="CPython 3.10 required",
            ),
            subprocess.CompletedProcess(args=(), returncode=0, stdout="", stderr=""),
        )
        with (
            mock.patch.dict(os.environ, {}, clear=False),
            mock.patch.object(
                MODULE,
                "_backend_python_candidates",
                return_value=[incompatible, compatible],
            ),
            mock.patch.object(MODULE.subprocess, "run", side_effect=results) as run,
        ):
            os.environ.pop("DM_TACTILE_STUDIO_PYTHON", None)
            selected = MODULE._select_backend_python(ROOT, require_xense=True)

        self.assertEqual(selected, compatible)
        self.assertEqual(run.call_count, 2)
        self.assertIn("xensesdk", run.call_args.args[0][2])


if __name__ == "__main__":
    unittest.main()
