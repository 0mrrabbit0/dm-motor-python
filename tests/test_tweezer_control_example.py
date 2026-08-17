import importlib.util
import csv
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace


_EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "11_tactile_tweezer_control.py"
_SPEC = importlib.util.spec_from_file_location("tweezer_control_example", _EXAMPLE)
assert _SPEC is not None and _SPEC.loader is not None
_MODULE = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_MODULE)


class _FakeGripper:
    def __init__(self) -> None:
        self.targets = []
        self.stop_count = 0

    def set_grasp_force(self, target_force_n):
        self.targets.append(target_force_n)

    def stop_tactile(self):
        self.stop_count += 1


class _FakeRamp:
    def __init__(self) -> None:
        self.targets = []

    def select(self, target_force_n):
        self.targets.append(target_force_n)


class TweezerControlExampleTests(unittest.TestCase):
    def test_force_targets_must_define_an_open_and_close_window(self):
        _MODULE._validate_force_targets(0.1, 0.3)
        with self.assertRaisesRegex(ValueError, "open-force"):
            _MODULE._validate_force_targets(0.0, 0.3)
        with self.assertRaisesRegex(ValueError, "close-force"):
            _MODULE._validate_force_targets(0.3, 0.3)

    def test_c_and_o_update_force_without_releasing_the_gripper(self):
        gripper = _FakeGripper()
        ramp = _FakeRamp()

        mode, should_exit = _MODULE._apply_key(
            gripper,
            ramp,
            "c",
            open_force_n=0.1,
            close_force_n=0.3,
            mode="OPEN",
        )
        self.assertEqual((mode, should_exit), ("CLOSED", False))
        mode, should_exit = _MODULE._apply_key(
            gripper,
            ramp,
            "o",
            open_force_n=0.1,
            close_force_n=0.3,
            mode=mode,
        )

        self.assertEqual((mode, should_exit), ("OPEN", False))
        self.assertEqual(ramp.targets, [0.3, 0.1])
        self.assertEqual(gripper.targets, [])
        self.assertEqual(gripper.stop_count, 0)

    def test_force_target_ramp_avoids_a_force_step(self):
        gripper = _FakeGripper()
        ramp = _MODULE.ForceTargetRamp(
            0.1,
            rise_rate_n_s=0.2,
            fall_rate_n_s=0.3,
            now_s=10.0,
        )
        ramp.select(0.6)

        self.assertAlmostEqual(ramp.update(gripper, 10.5), 0.2)
        self.assertAlmostEqual(ramp.update(gripper, 11.0), 0.3)
        self.assertEqual(len(gripper.targets), 2)
        self.assertAlmostEqual(gripper.targets[0], 0.2)
        self.assertAlmostEqual(gripper.targets[1], 0.3)

        ramp.select(0.1)
        self.assertAlmostEqual(ramp.update(gripper, 11.5), 0.15)
        self.assertAlmostEqual(gripper.targets[-1], 0.15)

    def test_q_stops_tactile_control(self):
        gripper = _FakeGripper()
        ramp = _FakeRamp()

        mode, should_exit = _MODULE._apply_key(
            gripper,
            ramp,
            "q",
            open_force_n=0.1,
            close_force_n=0.3,
            mode="OPEN",
        )

        self.assertEqual(mode, "OPEN")
        self.assertTrue(should_exit)
        self.assertEqual(gripper.stop_count, 1)
        self.assertEqual(ramp.targets, [])

    def test_debug_recorder_writes_csv_and_dependency_free_svg(self):
        state = SimpleNamespace(
            adaptive_force_n=0.31,
            control_force_n=0.29,
            left_force_n=0.28,
            right_force_n=0.30,
            actual_opening_pct=42.0,
            close_speed_pct_s=-1.5,
            actual_motor_torque_nm=0.21,
            motor_torque_limit_nm=0.40,
            slip_probability=0.12,
            constraint_active=False,
            tactile_age_ms=4.0,
        )
        with tempfile.TemporaryDirectory() as directory:
            recorder = _MODULE.TweezerDebugRecorder(
                Path(directory), started_s=10.0
            )
            recorder.event("C", 10.1)
            recorder.record(
                state,
                mode="CLOSED",
                desired_force_n=0.6,
                command_force_n=0.2,
                now_s=10.2,
            )
            csv_path, svg_path = recorder.save()

            with csv_path.open(encoding="utf-8", newline="") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["mode"], "CLOSED")
            self.assertAlmostEqual(float(rows[0]["actual_motor_torque_nm"]), 0.21)
            svg = svg_path.read_text(encoding="utf-8")
            self.assertIn("<svg", svg)
            self.assertIn("Tactile tweezer oscillation trace", svg)
            self.assertIn(">C</text>", svg)


if __name__ == "__main__":
    unittest.main()
