import unittest
from unittest.mock import patch

from dm_motor.gripper import GripperController, GripperMode


class _FakeDevice:
    def __init__(self):
        self.commands = []

    def control_mit(self, can_id, *, kp, kd, q=0, dq=0, tau=0):
        self.commands.append({"kp": kp, "kd": kd, "q": q, "dq": dq, "tau": tau})


class _FakeLugre:
    def __init__(self):
        self.reset_count = 0
        self.step_count = 0

    def reset(self):
        self.reset_count += 1

    def step(self, velocity, period):
        self.step_count += 1
        return 0.5


class _FailingControlDevice:
    def get_feedback(self, mst_id):
        return {
            "q": 0.5,
            "dq": 0.0,
            "tau": 0.0,
            "err": 1,
            "t_mos": 25,
            "t_rotor": 25,
        }

    def control_mit(self, can_id, *, kp, kd, q=0, dq=0, tau=0):
        raise RuntimeError("USB write failed")

    def disable(self, can_id):
        pass


class _NoFeedbackDevice:
    def enable(self, can_id):
        pass

    def disable(self, can_id):
        pass

    def control_mit(self, can_id, *, kp, kd, q=0, dq=0, tau=0):
        pass

    def get_feedback_snapshot(self, mst_id):
        return None, None


class GripperOpenLimitTests(unittest.TestCase):
    def setUp(self):
        self.device = _FakeDevice()
        self.controller = GripperController(self.device, can_id=1, mst_id=0x11)
        self.controller._calibrated = True
        self.controller._angle_close = 0.0
        self.controller._angle_open = 4.0
        self.controller._ensure_loop = lambda: None

    def test_full_open_target_stays_inside_calibrated_hard_stop(self):
        self.assertAlmostEqual(self.controller._clamp_angle(4.0), 3.98)

    def test_repeated_position_target_does_not_restart_trajectory(self):
        self.controller._target_angle = self.controller._safe_open_angle()
        self.controller._mode = GripperMode.POSITION
        original_trajectory = object()
        self.controller._traj = original_trajectory

        self.controller.move_to_angle(self.controller._angle_open)

        self.assertIs(self.controller._traj, original_trajectory)

    def test_holding_does_not_reuse_lugre_motion_torque(self):
        lugre = _FakeLugre()
        self.controller._lugre = lugre
        self.controller._pos = self.controller._safe_open_angle()
        self.controller._tau_cmd_filtered = 0.5

        self.controller._step_position(self.controller._safe_open_angle(), None)

        self.assertEqual(lugre.step_count, 0)
        self.assertGreaterEqual(lugre.reset_count, 1)
        self.assertEqual(self.device.commands[-1]["tau"], 0.0)

    def test_outward_torque_is_blocked_at_open_limit(self):
        self.controller._pos = self.controller._safe_open_angle()

        self.controller._step_torque(0.3)

        self.assertEqual(self.device.commands[-1]["tau"], 0.0)

    def test_inward_torque_is_allowed_at_open_limit(self):
        self.controller._pos = self.controller._safe_open_angle()

        self.controller._step_torque(-0.3)

        self.assertEqual(self.device.commands[-1]["tau"], -0.3)

    def test_tactile_reference_maps_closing_speed_to_motor_direction(self):
        self.controller._pos = 2.0
        self.controller.set_tactile_reference(
            50.0,
            close_speed_pct_s=10.0,
            kp=1.0,
            kd=1.2,
        )
        reference = (
            self.controller._tactile_reference_angle,
            self.controller._tactile_reference_velocity,
            self.controller._tactile_reference_kp,
            self.controller._tactile_reference_kd,
            self.controller._tactile_reference_torque_limit_nm,
            self.controller._tactile_reference_time,
            self.controller._tactile_reference_timeout_s,
        )

        self.controller._step_tactile(*reference)

        command = self.device.commands[-1]
        self.assertAlmostEqual(command["q"], 2.0)
        self.assertAlmostEqual(command["dq"], -0.4)
        self.assertEqual(command["kp"], 1.0)
        self.assertEqual(command["kd"], 1.2)

    def test_tactile_reference_rejects_excessive_speed_and_gain(self):
        with self.assertRaises(ValueError):
            self.controller.set_tactile_reference(50.0, 100.1)
        with self.assertRaises(ValueError):
            self.controller.set_tactile_reference(50.0, -60.1)
        with self.assertRaises(ValueError):
            self.controller.set_tactile_reference(50.0, 10.0, kp=5.1)
        with self.assertRaises(ValueError):
            self.controller.set_tactile_reference(
                50.0,
                10.0,
                torque_limit_nm=self.controller.tau_safety + 0.1,
            )

    def test_tactile_reference_is_lead_bounded_against_feedback(self):
        self.controller._pos = self.controller._pct_to_rad(50.0)

        self.controller.set_tactile_reference(0.0, 20.0)

        self.assertAlmostEqual(
            self.controller._rad_to_pct(self.controller._tactile_reference_angle),
            48.0,
        )

    def test_tactile_position_probe_clips_complete_pd_effort(self):
        self.controller._pos = self.controller._pct_to_rad(50.0)
        self.controller._vel = 0.0
        self.controller.set_tactile_reference(
            0.0,
            2.0,
            kp=5.0,
            kd=5.0,
            torque_limit_nm=0.25,
        )
        reference = (
            self.controller._tactile_reference_angle,
            self.controller._tactile_reference_velocity,
            self.controller._tactile_reference_kp,
            self.controller._tactile_reference_kd,
            self.controller._tactile_reference_torque_limit_nm,
            self.controller._tactile_reference_time,
            self.controller._tactile_reference_timeout_s,
        )

        self.controller._step_tactile(*reference)

        command = self.device.commands[-1]
        self.assertEqual(command["kp"], 0)
        self.assertEqual(command["kd"], 0)
        self.assertAlmostEqual(command["tau"], -0.25)

    def test_stale_tactile_reference_becomes_damped_hold(self):
        self.controller._pos = 1.25

        self.controller._step_tactile(1.0, -0.2, 1.0, 1.2, None, 0.0, 0.1)

        command = self.device.commands[-1]
        self.assertEqual(command["q"], 1.25)
        self.assertEqual(command["dq"], 0.0)
        self.assertEqual(command["tau"], 0.0)

    def test_tactile_torque_maps_closing_positive_and_is_watchdog_protected(self):
        self.controller._pos = 2.0
        self.controller.set_tactile_torque_reference(0.08, kd=0.2)
        reference = (
            self.controller._tactile_torque_reference_nm,
            self.controller._tactile_torque_kd,
            self.controller._tactile_torque_reference_time,
            self.controller._tactile_torque_reference_timeout_s,
        )

        self.controller._step_tactile_torque(*reference)
        self.assertAlmostEqual(self.device.commands[-1]["tau"], -0.08)

        self.controller._step_tactile_torque(-0.08, 0.2, 0.0, 0.1)
        self.assertEqual(self.device.commands[-1]["tau"], 0.0)

    def test_tactile_torque_supports_bounded_closing_velocity(self):
        self.controller._pos = 2.0
        self.controller.set_tactile_torque_reference(
            0.08,
            close_speed_pct_s=2.0,
            kd=0.5,
        )
        reference = (
            self.controller._tactile_torque_reference_nm,
            self.controller._tactile_torque_kd,
            self.controller._tactile_torque_reference_time,
            self.controller._tactile_torque_reference_timeout_s,
            self.controller._tactile_torque_reference_velocity,
        )

        self.controller._step_tactile_torque(*reference)

        command = self.device.commands[-1]
        self.assertAlmostEqual(command["tau"], -0.08)
        self.assertAlmostEqual(command["dq"], -0.08)

    def test_tactile_torque_velocity_is_blocked_at_close_limit(self):
        self.controller._pos = self.controller._angle_close
        self.controller._step_tactile_torque(
            -0.08,
            0.5,
            1e20,
            0.1,
            -0.08,
        )

        command = self.device.commands[-1]
        self.assertEqual(command["tau"], 0.0)
        self.assertEqual(command["dq"], 0.0)

    def test_tactile_torque_is_blocked_at_both_calibrated_limits(self):
        self.controller._pos = self.controller._safe_open_angle()
        self.controller._step_tactile_torque(0.08, 0.1, 1e20, 0.1)
        self.assertEqual(self.device.commands[-1]["tau"], 0.0)

        self.controller._pos = self.controller._angle_close
        self.controller._step_tactile_torque(-0.08, 0.1, 1e20, 0.1)
        self.assertEqual(self.device.commands[-1]["tau"], 0.0)

    def test_control_loop_converts_send_exception_to_fault(self):
        controller = GripperController(_FailingControlDevice(), can_id=1, mst_id=0x11)
        controller._calibrated = True
        controller._angle_close = 0.0
        controller._angle_open = 4.0
        controller._stroke_mm = 50.0
        controller._running = True
        controller._enabled = True

        controller._control_loop()

        state = controller.get_state()
        self.assertFalse(controller._running)
        self.assertFalse(state["enabled"])
        self.assertIn("USB write failed", state["fault_reason"])

    def test_enable_fails_before_starting_loop_without_fresh_feedback(self):
        controller = GripperController(_NoFeedbackDevice(), can_id=1, mst_id=0x11)

        with (
            patch("dm_motor.gripper.time.sleep"),
            self.assertRaisesRegex(RuntimeError, "MST_ID 0x11"),
        ):
            controller.enable()

        self.assertFalse(controller._enabled)
        self.assertFalse(controller._running)


if __name__ == "__main__":
    unittest.main()
