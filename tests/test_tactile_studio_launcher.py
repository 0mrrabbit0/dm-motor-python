import importlib.util
import io
import json
import os
import subprocess
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest import mock


ROOT = Path(__file__).resolve().parent.parent
SPEC = importlib.util.spec_from_file_location(
    "tactile_studio_launcher",
    ROOT / "apps/tactile_studio/launch.py",
)
assert SPEC is not None and SPEC.loader is not None
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class TactileStudioLauncherTests(unittest.TestCase):
    def test_launcher_belongs_to_the_standalone_application(self):
        self.assertTrue((ROOT / "apps/tactile_studio/launch.py").is_file())
        self.assertFalse((ROOT / "examples/07_tactile_viewer.py").exists())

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

    def test_desktop_defaults_to_non_owning_observer_mode(self):
        with mock.patch.object(sys, "argv", ["launch.py"]):
            args = MODULE.parse_args()

        options = MODULE._desktop_backend_options(args)

        self.assertIn("--observe", options)
        self.assertNotIn("--direct", options)

    def test_direct_mode_remains_available_explicitly(self):
        with mock.patch.object(
            sys,
            "argv",
            ["launch.py", "--direct", "--serial", "LEFT"],
        ):
            args = MODULE.parse_args()

        options = MODULE._desktop_backend_options(args)

        self.assertIn("--direct", options)
        self.assertIn("LEFT", options)
        self.assertNotIn("--observe", options)

    def test_desktop_forwards_device_paths_without_mechanism_override(self):
        calibration = Path("/tmp/gripper_calibration.json")
        calibration_directory = Path("/tmp/mechanical-calibrations")
        tactile_control = Path("/tmp/tactile_control.json")
        tactile_directory = Path("/tmp/tactile-calibrations")
        friction = Path("/tmp/gripper_friction.json")
        with mock.patch.object(
            sys,
            "argv",
            [
                "launch.py",
                "--calibration",
                str(calibration),
                "--calibration-dir",
                str(calibration_directory),
                "--tactile-control",
                str(tactile_control),
                "--tactile-calibration-dir",
                str(tactile_directory),
                "--friction-model",
                str(friction),
            ],
        ):
            args = MODULE.parse_args()

        options = MODULE._desktop_backend_options(args)

        self.assertNotIn("--mechanism", options)
        calibration_index = options.index("--calibration")
        friction_index = options.index("--friction-model")
        calibration_directory_index = options.index("--calibration-dir")
        tactile_control_index = options.index("--tactile-control")
        tactile_directory_index = options.index("--tactile-calibration-dir")
        self.assertEqual(options[calibration_index + 1], str(calibration))
        self.assertEqual(
            options[calibration_directory_index + 1],
            str(calibration_directory),
        )
        self.assertEqual(options[friction_index + 1], str(friction))
        self.assertEqual(options[tactile_control_index + 1], str(tactile_control))
        self.assertEqual(
            options[tactile_directory_index + 1],
            str(tactile_directory),
        )

    def test_desktop_runtime_is_xense_capable_for_in_app_direct_connect(self):
        with mock.patch.object(sys, "argv", ["launch.py"]):
            args = MODULE.parse_args()
        selected = Path(sys.executable)
        with (
            mock.patch.object(MODULE, "_select_backend_python", return_value=selected) as choose,
            mock.patch.object(MODULE, "_configure_backend_environment"),
            mock.patch.object(MODULE.subprocess, "call", return_value=0),
        ):
            result = MODULE._run_desktop(args)

        self.assertEqual(result, 0)
        choose.assert_called_once_with(ROOT, require_xense=True)

    def test_sensor_scan_outputs_machine_readable_device_list(self):
        sensor = SimpleNamespace(
            enumerate=lambda: (
                SimpleNamespace(serial_number="XENSE-L", camera_id=3),
                SimpleNamespace(serial_number="XENSE-R", camera_id="video4"),
            )
        )
        output = io.StringIO()
        with mock.patch.object(MODULE, "XenseSensor", sensor, create=True), redirect_stdout(output):
            result = MODULE._scan_sensors()

        self.assertEqual(result, 0)
        self.assertEqual(
            json.loads(output.getvalue()),
            [
                {"serial_number": "XENSE-L", "camera_id": "3"},
                {"serial_number": "XENSE-R", "camera_id": "video4"},
            ],
        )


if __name__ == "__main__":
    unittest.main()
