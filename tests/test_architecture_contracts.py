import ast
import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import dm_motor.gripper as legacy_motor_controller
import dm_motor.sdk as legacy_motor_sdk
import dm_tactile.control_models as legacy_control_models
from dm_gripper import AdmittanceConfig, Gripper
from dm_gripper.adapters.config.json_store import resolve_gripper_calibration
from dm_gripper.adapters.dm_motor import controller as motor_controller
from dm_gripper.adapters.dm_motor import sdk as motor_sdk
from dm_gripper.api.client import Gripper as ApiGripper
from dm_gripper.domain import control_models


ROOT = Path(__file__).resolve().parents[1]


class ArchitectureContractTests(unittest.TestCase):
    def test_public_facade_and_legacy_names_resolve_to_one_implementation(self):
        self.assertIs(Gripper, ApiGripper)
        self.assertIs(AdmittanceConfig, control_models.AdmittanceConfig)
        self.assertIs(legacy_motor_controller, motor_controller)
        self.assertIs(legacy_motor_sdk, motor_sdk)
        self.assertIs(legacy_control_models, control_models)

    def test_domain_does_not_import_hardware_or_application_modules(self):
        forbidden = (
            "dm_motor",
            "dm_tactile",
            "dm_gripper.adapters",
            "dm_gripper.application",
            "dm_gripper.api",
            "xensesdk",
            "usb",
        )
        violations = []
        for path in sorted((ROOT / "src/dm_gripper/domain").rglob("*.py")):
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
            "domain": (
                "dm_gripper.adapters",
                "dm_gripper.application",
                "dm_gripper.api",
                "dm_gripper.runtime",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
            "ports": (
                "dm_gripper.adapters",
                "dm_gripper.application",
                "dm_gripper.api",
                "dm_gripper.runtime",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
            "application": (
                "dm_gripper.adapters",
                "dm_gripper.api",
                "dm_gripper.runtime",
                "dm_motor",
                "dm_tactile",
                "usb",
                "xensesdk",
            ),
            "api": (
                "dm_gripper.adapters",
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
            "dm_gripper.adapters",
            "dm_gripper.application",
            "dm_gripper.domain",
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
                    {"angle_close": 0.0, "angle_open": 7.0, "stroke_mm": None}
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
