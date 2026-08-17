import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from dm_gripper.infrastructure.config.calibration import write_gripper_calibration
from dm_gripper.infrastructure.config.calibration_archive import (
    MechanicalCalibrationArchive,
    TactileCalibrationArchive,
    default_mechanical_calibration_directory,
    default_tactile_calibration_directory,
)


class MechanicalCalibrationArchiveTests(unittest.TestCase):
    @staticmethod
    def _write_record(path: Path, angle_open: float) -> None:
        write_gripper_calibration(
            str(path),
            mechanism="rack_and_pinion",
            angle_close=0.0,
            angle_open=angle_open,
            stroke_mm=70.0,
        )

    def test_each_calibration_is_unique_and_previous_record_is_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            archive = MechanicalCalibrationArchive(directory)
            first_path, first_id, first_created = archive.allocate_path(
                mechanism="rack_and_pinion",
                can_id=1,
            )
            self._write_record(first_path, 7.0)
            first = archive.activate(
                first_path,
                calibration_id=first_id,
                created_at=first_created,
                mechanism="rack_and_pinion",
                can_id=1,
                master_id=17,
                adapter_serial="ADAPTER",
            )
            first_contents = first_path.read_bytes()

            second_path, second_id, second_created = archive.allocate_path(
                mechanism="rack_and_pinion",
                can_id=1,
            )
            self._write_record(second_path, 7.5)
            second = archive.activate(
                second_path,
                calibration_id=second_id,
                created_at=second_created,
                mechanism="rack_and_pinion",
                can_id=1,
                master_id=17,
                adapter_serial="ADAPTER",
            )

            self.assertNotEqual(first.path, second.path)
            self.assertNotEqual(first.calibration_id, second.calibration_id)
            self.assertEqual(first_path.read_bytes(), first_contents)
            self.assertEqual(archive.resolve_active(), second_path)
            self.assertEqual(archive.describe_active(), second)
            self.assertEqual(len(list(Path(directory).glob("*.json"))), 3)

    def test_manifest_cannot_escape_the_archive_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            archive = MechanicalCalibrationArchive(directory)
            archive.directory.mkdir(parents=True, exist_ok=True)
            archive.manifest_path.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "active_file": "../outside.json",
                    }
                ),
                encoding="utf-8",
            )

            with self.assertRaisesRegex(ValueError, "active_file"):
                archive.resolve_active()

    def test_default_directory_uses_xdg_configuration_home(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.dict(os.environ, {"XDG_CONFIG_HOME": directory}):
                selected = default_mechanical_calibration_directory()

            self.assertEqual(
                selected,
                Path(directory) / "dm-gripper/calibrations/mechanical",
            )


class TactileCalibrationArchiveTests(unittest.TestCase):
    @staticmethod
    def _write_record(path: Path, bias: float) -> None:
        sensor = lambda serial: {
            "serial_number": serial,
            "validated": True,
            "normal_axis": 2,
            "force_bias_raw": [0.0, 0.0, bias],
            "force_scale_n_per_raw": [1.0, 1.0, 1.0],
            "normal_force_absolute": True,
            "depth_zero_raw": 0.0,
            "depth_sign": 1.0,
            "depth_scale_mm_per_raw": 1.0,
        }
        path.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "left": sensor("LEFT"),
                    "right": sensor("RIGHT"),
                    "runtime": {},
                    "direct_force": {},
                }
            ),
            encoding="utf-8",
        )

    def test_each_complete_tactile_config_is_unique(self):
        with tempfile.TemporaryDirectory() as directory:
            archive = TactileCalibrationArchive(directory)
            first_path, first_id, first_created = archive.allocate_path(
                left_serial="LEFT",
                right_serial="RIGHT",
            )
            self._write_record(first_path, 0.01)
            first = archive.activate(
                first_path,
                calibration_id=first_id,
                created_at=first_created,
                left_serial="LEFT",
                right_serial="RIGHT",
            )
            first_contents = first_path.read_bytes()

            second_path, second_id, second_created = archive.allocate_path(
                left_serial="LEFT",
                right_serial="RIGHT",
            )
            self._write_record(second_path, 0.02)
            second = archive.activate(
                second_path,
                calibration_id=second_id,
                created_at=second_created,
                left_serial="LEFT",
                right_serial="RIGHT",
            )

            self.assertNotEqual(first.path, second.path)
            self.assertEqual(first_path.read_bytes(), first_contents)
            self.assertEqual(archive.resolve_active(), second_path)
            self.assertEqual(archive.describe_active(), second)

    def test_tactile_default_directory_uses_xdg_configuration_home(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.dict(os.environ, {"XDG_CONFIG_HOME": directory}):
                selected = default_tactile_calibration_directory()

            self.assertEqual(
                selected,
                Path(directory) / "dm-gripper/calibrations/tactile",
            )


if __name__ == "__main__":
    unittest.main()
