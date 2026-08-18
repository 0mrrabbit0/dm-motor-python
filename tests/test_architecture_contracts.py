import ast
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import dm_gripper
from dm_gripper import AdmittanceConfig, Gripper
from dm_gripper.api.client import Gripper as ApiGripper
from dm_gripper.core import control_models
from dm_gripper.infrastructure.config.json_store import resolve_gripper_calibration


ROOT = Path(__file__).resolve().parents[1]


class ArchitectureContractTests(unittest.TestCase):
    def test_public_facade_resolves_to_the_api_implementation(self):
        self.assertIs(Gripper, ApiGripper)
        self.assertIs(AdmittanceConfig, control_models.AdmittanceConfig)

    def test_removed_experimental_tactile_api_is_not_exported(self):
        for name in ("grasp_tactile", "get_tactile_state", "release_tactile"):
            self.assertFalse(hasattr(Gripper, name), name)

    def test_dm_gripper_is_the_only_source_package(self):
        packages = {
            path.name
            for path in (ROOT / "src").iterdir()
            if path.is_dir() and (path / "__init__.py").is_file()
        }
        self.assertEqual(packages, {"dm_gripper"})

    def test_basic_sdk_import_does_not_require_numpy(self):
        code = """
import builtins
original_import = builtins.__import__
def without_numpy(name, *args, **kwargs):
    if name == 'numpy' or name.startswith('numpy.'):
        raise ImportError('NumPy intentionally unavailable')
    return original_import(name, *args, **kwargs)
builtins.__import__ = without_numpy
import dm_gripper
assert dm_gripper.Gripper is not None
"""
        environment = dict(os.environ)
        environment["PYTHONPATH"] = str(ROOT / "src")
        completed = subprocess.run(
            [sys.executable, "-c", code],
            cwd=ROOT,
            env=environment,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)

    def test_motor_driver_import_does_not_require_numpy(self):
        code = """
import builtins
original_import = builtins.__import__
def without_numpy(name, *args, **kwargs):
    if name == 'numpy' or name.startswith('numpy.'):
        raise ImportError('NumPy intentionally unavailable')
    return original_import(name, *args, **kwargs)
builtins.__import__ = without_numpy
from dm_gripper.hal.motor.damiao import DmDevice, GripperController
assert DmDevice is not None
assert GripperController is not None
"""
        environment = dict(os.environ)
        environment["PYTHONPATH"] = str(ROOT / "src")
        completed = subprocess.run(
            [sys.executable, "-c", code],
            cwd=ROOT,
            env=environment,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)

    def test_hal_is_grouped_by_interfaces_device_type_and_vendor(self):
        hal_root = ROOT / "src/dm_gripper/hal"
        packages = {
            path.name
            for path in hal_root.iterdir()
            if path.is_dir() and (path / "__init__.py").is_file()
        }
        self.assertEqual(packages, {"interfaces", "motor", "tactile"})
        self.assertTrue((hal_root / "motor/damiao/__init__.py").is_file())
        self.assertTrue((hal_root / "tactile/xense/__init__.py").is_file())
        self.assertTrue((hal_root / "registry.py").is_file())
        self.assertTrue(
            (ROOT / "src/dm_gripper/infrastructure/config/__init__.py").is_file()
        )
        for removed in ("domain", "ports", "adapters"):
            self.assertFalse((ROOT / f"src/dm_gripper/{removed}").exists())
        self.assertFalse((ROOT / "src/dm_gripper/runtime/factories.py").exists())

    def test_simulation_is_not_part_of_the_sdk_public_api(self):
        self.assertFalse(hasattr(dm_gripper, "MockTactileSensor"))
        simulated_sources = [
            path
            for path in (ROOT / "src/dm_gripper").rglob("*.py")
            if "mock" in path.name.lower() or "fake" in path.name.lower()
        ]
        self.assertEqual(simulated_sources, [])

    def test_product_code_does_not_import_removed_namespaces(self):
        violations = []
        for relative_root in ("src/dm_gripper", "apps", "examples", "packaging"):
            for path in sorted((ROOT / relative_root).rglob("*.py")):
                tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
                for node in ast.walk(tree):
                    if isinstance(node, ast.Import):
                        names = [alias.name for alias in node.names]
                    elif isinstance(node, ast.ImportFrom) and node.module:
                        names = [node.module]
                    else:
                        continue
                    for name in names:
                        if name in {"dm_motor", "dm_tactile"} or name.startswith(
                            (
                                "dm_motor.",
                                "dm_tactile.",
                                "dm_gripper.domain",
                                "dm_gripper.ports",
                                "dm_gripper.adapters",
                                "dm_gripper.runtime.factories",
                            )
                        ):
                            violations.append(
                                f"{path.relative_to(ROOT)} imports {name}"
                            )
        self.assertEqual(violations, [])

    def test_core_does_not_import_hardware_or_application_modules(self):
        forbidden = (
            "dm_motor",
            "dm_tactile",
            "dm_gripper.hal",
            "dm_gripper.infrastructure",
            "dm_gripper.application",
            "dm_gripper.api",
            "dm_gripper.runtime",
            "xensesdk",
            "usb",
        )
        violations = []
        for path in sorted((ROOT / "src/dm_gripper/core").rglob("*.py")):
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                names = []
                if isinstance(node, ast.Import):
                    names = [alias.name for alias in node.names]
                elif isinstance(node, ast.ImportFrom) and node.module:
                    names = [node.module]
                for name in names:
                    if name.startswith(forbidden):
                        violations.append(f"{path.relative_to(ROOT)} imports {name}")
        self.assertEqual(violations, [])

    def test_layer_imports_follow_the_documented_direction(self):
        rules = {
            "core": (
                "dm_gripper.hal",
                "dm_gripper.infrastructure",
                "dm_gripper.application",
                "dm_gripper.api",
                "dm_gripper.runtime",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
            "hal/interfaces": (
                "dm_gripper.hal.motor",
                "dm_gripper.hal.tactile",
                "dm_gripper.hal.registry",
                "dm_gripper.infrastructure",
                "dm_gripper.application",
                "dm_gripper.api",
                "dm_gripper.runtime",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
            "application": (
                "dm_gripper.hal.motor",
                "dm_gripper.hal.tactile",
                "dm_gripper.hal.registry",
                "dm_gripper.infrastructure",
                "dm_gripper.api",
                "dm_gripper.runtime",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
            "api": (
                "dm_gripper.hal.motor",
                "dm_gripper.hal.tactile",
                "dm_gripper.hal.registry",
                "dm_gripper.infrastructure",
                "dm_gripper.cli",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
        }
        violations = []
        for layer, forbidden in rules.items():
            for path in sorted((ROOT / f"src/dm_gripper/{layer}").rglob("*.py")):
                tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
                for node in ast.walk(tree):
                    if isinstance(node, ast.Import):
                        names = [alias.name for alias in node.names]
                    elif isinstance(node, ast.ImportFrom) and node.module:
                        names = [node.module]
                    else:
                        continue
                    for name in names:
                        if name.startswith(forbidden):
                            violations.append(
                                f"{path.relative_to(ROOT)} imports {name}"
                            )
        self.assertEqual(violations, [])

    def test_studio_uses_versioned_sdk_boundaries(self):
        forbidden = (
            "dm_gripper.hal",
            "dm_gripper.infrastructure",
            "dm_gripper.application",
            "dm_gripper.core",
            "dm_motor",
            "dm_tactile",
        )
        violations = []
        backend = ROOT / "apps/tactile_studio/backend"
        for path in sorted(backend.rglob("*.py")):
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    names = [alias.name for alias in node.names]
                elif isinstance(node, ast.ImportFrom) and node.module:
                    names = [node.module]
                else:
                    continue
                for name in names:
                    if name.startswith(forbidden):
                        violations.append(f"{path.relative_to(ROOT)} imports {name}")
        self.assertEqual(violations, [])

    def test_device_profile_resolution_is_external_and_explicit(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            profile = root / "devices/gripper-a"
            profile.mkdir(parents=True)
            calibration = profile / "gripper_calibration.json"
            calibration.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "mechanism": "rack_and_pinion",
                        "angle_close": 0.0,
                        "angle_open": 7.0,
                        "stroke_mm": None,
                    }
                ),
                encoding="utf-8",
            )
            (root / "active-device.json").write_text(
                json.dumps({"device_id": "gripper-a"}),
                encoding="utf-8",
            )
            with patch.dict(
                os.environ,
                {"DM_GRIPPER_CONFIG_DIR": str(root)},
                clear=True,
            ):
                selected = resolve_gripper_calibration()
            self.assertEqual(Path(selected), calibration.resolve())

    def test_delivery_does_not_embed_live_device_calibration(self):
        assembler = (ROOT / "packaging/assemble_delivery.py").read_text(
            encoding="utf-8"
        )
        tactile_profile = (ROOT / "packaging/profiles/tactile-gpu.toml").read_text(
            encoding="utf-8"
        )
        self.assertNotIn('ROOT / "tactile_control.json"', assembler)
        self.assertIn(
            'ROOT / "configs/examples/tactile_control.example.json"',
            assembler,
        )
        self.assertIn("include_tactile_template = true", tactile_profile)

    def test_delivery_profiles_declare_distinct_runtime_capabilities(self):
        basic_profile = (ROOT / "packaging/profiles/basic.toml").read_text(
            encoding="utf-8"
        )
        tactile_profile = (ROOT / "packaging/profiles/tactile-gpu.toml").read_text(
            encoding="utf-8"
        )
        self.assertIn('delivery_suffix = "-basic"', basic_profile)
        self.assertIn('required_calibrations = ["mechanical"]', basic_profile)
        self.assertIn("requires_tactile = false", basic_profile)
        self.assertIn('delivery_suffix = "-tactile-gpu"', tactile_profile)
        self.assertIn(
            'required_calibrations = ["mechanical", "tactile"]',
            tactile_profile,
        )
        self.assertIn("requires_tactile = true", tactile_profile)
        self.assertIn("requires_gpu = true", tactile_profile)

        studio_profile = (ROOT / "packaging/profiles/studio-gpu.toml").read_text(
            encoding="utf-8"
        )
        self.assertIn('id = "studio-gpu"', studio_profile)
        self.assertIn('product = "dm-tactile-studio"', studio_profile)
        self.assertIn(
            'required_calibrations = ["mechanical", "tactile"]',
            studio_profile,
        )
        self.assertIn("requires_tactile = true", studio_profile)
        self.assertIn("requires_gpu = true", studio_profile)

    def test_studio_delivery_does_not_require_the_source_checkout(self):
        rust_shell = (
            ROOT / "apps/tactile_studio/src-tauri/src/lib.rs"
        ).read_text(encoding="utf-8")
        deb_builder = (ROOT / "packaging/build_studio_deb.py").read_text(
            encoding="utf-8"
        )
        launcher = (ROOT / "packaging/studio_launcher.sh").read_text(
            encoding="utf-8"
        )
        assembler = (
            ROOT / "packaging/assemble_studio_delivery.py"
        ).read_text(encoding="utf-8")

        self.assertIn("DM_TACTILE_STUDIO_ROOT", rust_shell)
        self.assertIn('Path("usr/lib/dm-tactile-studio")', deb_builder)
        self.assertIn("stage_python_sidecar", deb_builder)
        self.assertIn('studio_root="/usr/lib/dm-tactile-studio"', launcher)
        self.assertIn("DM_TACTILE_STUDIO_PYTHON", launcher)
        self.assertIn("dm-tactile-studio", assembler)
        self.assertNotIn('ROOT / "gripper_calibration.json"', assembler)
        self.assertNotIn('ROOT / "tactile_control.json"', assembler)

    def test_delivery_captures_git_state_before_creating_staging_directory(self):
        assembler = (ROOT / "packaging/assemble_delivery.py").read_text(
            encoding="utf-8"
        )
        snapshot = assembler.index("source_state = _git_state()")
        staging = assembler.index("with tempfile.TemporaryDirectory")
        self.assertLess(snapshot, staging)
        self.assertIn("source_state=source_state", assembler)

    def test_maintenance_modules_are_compiled_for_binary_delivery(self):
        setup_script = (ROOT / "packaging/setup.py").read_text(encoding="utf-8")
        for module in (
            "dm_gripper.application.tactile_calibration",
            "dm_gripper.hal.motor.damiao.commissioning",
            "dm_gripper.infrastructure.config.calibration_archive",
        ):
            self.assertIn(f'"{module}"', setup_script)

    def test_device_profile_rejects_explicit_identity_mismatch(self):
        with tempfile.TemporaryDirectory() as directory:
            calibration = Path(directory) / "gripper_calibration.json"
            calibration.write_text(
                json.dumps(
                    {
                        "device_id": "gripper-b",
                        "angle_close": 0.0,
                        "angle_open": 7.0,
                        "stroke_mm": None,
                    }
                ),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "belongs to device"):
                resolve_gripper_calibration(calibration, device_id="gripper-a")

    def test_source_tree_contains_no_packaged_motor_calibration(self):
        self.assertFalse((ROOT / "src/dm_gripper/calibration.json").exists())
        self.assertFalse((ROOT / "src/dm_gripper/friction.json").exists())


if __name__ == "__main__":
    unittest.main()
