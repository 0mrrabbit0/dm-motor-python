import signal
import threading
import time
import unittest

import numpy as np

from dm_gripper import (
    AdmittanceConfig,
    AdmittanceProfile,
    Gripper,
    SlipControlConfig,
)
from dm_tactile import (
    DirectForceControllerConfig,
    DirectForceGraspCommand,
    InferenceBackend,
    SensorForceCalibration,
    SynchronizedTactileReader,
    TactileControllerConfig,
    TactileDeviceState,
    TactileGraspCommand,
    TactileGraspService,
    TactileHealth,
    TactileOutput,
    TactileSample,
    TactileSystemConfig,
)
from dm_tactile.perception import TactileObservationFilter


class _PlantMotor:
    def __init__(self, opening_pct: float = 60.0) -> None:
        self.opening_pct = opening_pct
        self.close_speed_pct_s = 0.0
        self._last_s = time.monotonic()
        self.references = []
        self.stop_count = 0
        self.torque_references = []
        self.close_torque_nm = 0.0
        self._lock = threading.Lock()

    def _advance(self) -> None:
        now_s = time.monotonic()
        dt_s = min(0.03, now_s - self._last_s)
        self._last_s = now_s
        self.opening_pct = max(
            0.0,
            min(100.0, self.opening_pct - self.close_speed_pct_s * dt_s),
        )

    def get_state(self):
        with self._lock:
            self._advance()
            return {
                "opening_pct": self.opening_pct,
                "opening_mm": self.opening_pct * 0.5,
                "error": 1,
                "enabled": True,
                "calibrated": True,
                "loop_alive": True,
                "closing_torque": self.close_torque_nm,
            }

    def force_n(self) -> float:
        with self._lock:
            self._advance()
            return max(0.0, (50.0 - self.opening_pct) * 0.5)

    def set_tactile_reference(self, opening_pct, close_speed_pct_s, **kwargs):
        with self._lock:
            self._advance()
            self.close_speed_pct_s = close_speed_pct_s
            self.references.append((opening_pct, close_speed_pct_s, kwargs))

    def set_tactile_torque_reference(self, close_torque_nm, **kwargs):
        with self._lock:
            self._advance()
            self.close_speed_pct_s = 0.0
            self.close_torque_nm = close_torque_nm
            self.torque_references.append((close_torque_nm, kwargs))

    def stop_tactile_reference(self):
        with self._lock:
            self._advance()
            self.close_speed_pct_s = 0.0
            self.close_torque_nm = 0.0
            self.stop_count += 1

    def move_to_pct(self, opening_pct, duration):
        with self._lock:
            self.opening_pct = opening_pct
            self.close_speed_pct_s = 0.0


class _PlantSource:
    def __init__(self, sensor_id: str, motor: _PlantMotor) -> None:
        self._sensor_id = sensor_id
        self._motor = motor
        self._open = False
        self._seq = 0

    @property
    def sensor_id(self):
        return self._sensor_id

    @property
    def is_open(self):
        return self._open

    def open(self):
        self._open = True

    def read(self):
        if not self._open:
            raise RuntimeError("source closed")
        time.sleep(0.005)
        force = self._motor.force_n()
        sample = TactileSample(
            sensor_id=self.sensor_id,
            frame_seq=self._seq,
            host_timestamp_ns=time.monotonic_ns(),
            sensor_timestamp_s=None,
            outputs={
                TactileOutput.FORCE_RESULTANT: np.asarray(
                    [0.0, 0.0, force], dtype=np.float64
                )
            },
            inference_backend=InferenceBackend.DISABLED,
        )
        self._seq += 1
        return sample

    def health(self):
        return TactileHealth(
            sensor_id=self.sensor_id,
            state=(TactileDeviceState.OPEN if self._open else TactileDeviceState.CLOSED),
            frames_read=self._seq,
            last_frame_host_ns=None,
            data_age_ms=None,
        )

    def close(self):
        self._open = False

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()


class _DelayedPlantSource(_PlantSource):
    def read(self):
        time.sleep(0.05)
        return super().read()


def _config() -> TactileSystemConfig:
    calibration = dict(
        validated=True,
        normal_axis=2,
        force_bias_raw=(0.0, 0.0, 0.0),
        force_scale_n_per_raw=(1.0, 1.0, 1.0),
    )
    return TactileSystemConfig(
        left=SensorForceCalibration(serial_number="LEFT", **calibration),
        right=SensorForceCalibration(serial_number="RIGHT", **calibration),
        controller=TactileControllerConfig(
            verified_max_close_speed_pct_s=20.0,
            force_stable_time_s=0.05,
            force_tolerance_n=0.12,
            max_pair_delta_ms=30.0,
            max_tactile_age_ms=120.0,
        ),
        direct_force=DirectForceControllerConfig(
            admittance_mass=0.05,
            force_gain_pct_s2_per_n=100.0,
            free_damping_s_inv=1.0,
            contact_damping_s_inv=10.0,
            force_rate_damping_per_n=0.25,
            force_rate_filter_time_constant_s=0.04,
            max_close_speed_pct_s=20.0,
            max_open_speed_pct_s=20.0,
            motor_kp=2.0,
            motor_kd=0.4,
            motor_torque_limit_nm=0.2,
            slip_target_multiplier=2.0,
        ),
    )


class SynchronizedReaderTests(unittest.TestCase):
    def test_returns_host_timestamp_nearest_pair(self):
        motor = _PlantMotor()
        left = _PlantSource("LEFT", motor)
        right = _PlantSource("RIGHT", motor)
        left.open()
        right.open()
        reader = SynchronizedTactileReader(
            left,
            right,
            max_pair_delta_ms=30.0,
        )
        reader.start()
        try:
            pair = reader.read_pair(timeout_s=0.5)
        finally:
            reader.stop()
            left.close()
            right.close()

        self.assertEqual(pair.left.sensor_id, "LEFT")
        self.assertEqual(pair.right.sensor_id, "RIGHT")
        self.assertLessEqual(pair.timestamp_delta_ms, 30.0)

    def test_timeout_reports_each_stream_health_and_pairing_delta(self):
        motor = _PlantMotor()
        left = _DelayedPlantSource("LEFT", motor)
        right = _DelayedPlantSource("RIGHT", motor)
        left.open()
        right.open()
        reader = SynchronizedTactileReader(
            left,
            right,
            max_pair_delta_ms=30.0,
        )
        reader.start()
        try:
            with self.assertRaisesRegex(
                Exception,
                r"LEFT:frames=0.*RIGHT:frames=0.*allowed_delta=30.0ms",
            ):
                reader.read_pair(timeout_s=0.01)
        finally:
            reader.stop()
            left.close()
            right.close()


class TactileGraspServiceTests(unittest.TestCase):
    def test_gripper_restores_python_sigint_after_xense_connection(self):
        original_handler = signal.getsignal(signal.SIGINT)
        vendor_handler = lambda signum, frame: None
        gripper = Gripper.__new__(Gripper)

        def simulate_xense_connection(*args, **kwargs):
            signal.signal(signal.SIGINT, vendor_handler)

        gripper._connect_tactile_impl = simulate_xense_connection
        try:
            gripper.connect_tactile("LEFT", "RIGHT", config_path="unused.json")
            self.assertEqual(signal.getsignal(signal.SIGINT), original_handler)
        finally:
            signal.signal(signal.SIGINT, original_handler)

    def test_gripper_restores_sigint_when_xense_connection_fails(self):
        original_handler = signal.getsignal(signal.SIGINT)
        vendor_handler = lambda signum, frame: None
        gripper = Gripper.__new__(Gripper)

        def fail_xense_connection(*args, **kwargs):
            signal.signal(signal.SIGINT, vendor_handler)
            raise RuntimeError("camera open failed")

        gripper._connect_tactile_impl = fail_xense_connection
        try:
            with self.assertRaisesRegex(RuntimeError, "camera open failed"):
                gripper.connect_tactile("LEFT", "RIGHT", config_path="unused.json")
            self.assertEqual(signal.getsignal(signal.SIGINT), original_handler)
        finally:
            signal.signal(signal.SIGINT, original_handler)

    def test_optional_viewer_stream_failure_does_not_block_force_service(self):
        class FailingPublisher:
            closed = False

            def start(self):
                raise OSError("socket unavailable")

            def close(self):
                self.closed = True

        motor = _PlantMotor()
        publisher = FailingPublisher()
        service = TactileGraspService(
            motor,
            _PlantSource("LEFT", motor),
            _PlantSource("RIGHT", motor),
            _config(),
            stream_publisher=publisher,
        )
        try:
            with self.assertWarnsRegex(RuntimeWarning, "viewer stream is unavailable"):
                service.connect()
            self.assertTrue(service.is_running)
            self.assertTrue(publisher.closed)
        finally:
            service.close()

    def test_latest_sensor_pair_is_forwarded_to_optional_viewer_stream(self):
        class Publisher:
            def __init__(self):
                self.started = False
                self.closed = False
                self.pairs = []

            def start(self):
                self.started = True

            def publish(self, samples):
                self.pairs.append(tuple(sample.sensor_id for sample in samples))

            def close(self):
                self.closed = True

        motor = _PlantMotor()
        publisher = Publisher()
        service = TactileGraspService(
            motor,
            _PlantSource("LEFT", motor),
            _PlantSource("RIGHT", motor),
            _config(),
            stream_publisher=publisher,
        )
        try:
            service.connect()
            deadline = time.monotonic() + 0.5
            while not publisher.pairs and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertTrue(publisher.started)
            self.assertIn(("LEFT", "RIGHT"), publisher.pairs)
        finally:
            service.close()
        self.assertTrue(publisher.closed)

    def test_continuous_grasp_reaches_force_and_release_opens(self):
        motor = _PlantMotor()
        service = TactileGraspService(
            motor,
            _PlantSource("LEFT", motor),
            _PlantSource("RIGHT", motor),
            _config(),
        )
        try:
            service.connect()
            service.start_grasp(
                TactileGraspCommand(
                    target_opening_pct=20.0,
                    target_force_n=1.0,
                    max_force_n=2.0,
                    max_close_speed_pct_s=20.0,
                    timeout_s=3.0,
                )
            )
            result = service.wait_for_result(timeout_s=3.5)

            self.assertTrue(result.success, result)
            self.assertTrue(result.force_reached)
            self.assertGreater(len(motor.references), 5)
            self.assertTrue(service.get_state().active)

            # The command timeout is only a grasp-acquisition deadline. Once
            # successful, background force holding must remain active.
            time.sleep(0.08)
            self.assertTrue(service.get_state().active)

            service.release(open_to_pct=80.0, max_open_speed_pct_s=30.0)
            deadline = time.monotonic() + 1.5
            while service.get_state().lifecycle.value != "disabled":
                self.assertLess(time.monotonic(), deadline)
                time.sleep(0.01)
            self.assertAlmostEqual(motor.get_state()["opening_pct"], 80.0)
        finally:
            service.close()

    def test_continuous_force_service_reaches_target_through_position_path(self):
        motor = _PlantMotor(opening_pct=52.0)
        service = TactileGraspService(
            motor,
            _PlantSource("LEFT", motor),
            _PlantSource("RIGHT", motor),
            _config(),
        )
        try:
            service.connect()
            service.start_force_grasp(
                DirectForceGraspCommand(
                    target_force_n=0.6,
                    timeout_s=3.0,
                    adaptive_slip=False,
                )
            )
            result = service.wait_for_result(timeout_s=3.5)

            self.assertTrue(result.success, result)
            self.assertGreaterEqual(result.contact_cycle, 1)
            self.assertEqual(len(motor.torque_references), 0)
            motion_references = [
                reference
                for reference in motor.references
                if reference[1] > 0.0
            ]
            self.assertTrue(motion_references)
            self.assertEqual(
                motion_references[0][2]["torque_limit_nm"],
                _config().direct_force.motor_torque_limit_nm,
            )
            state = service.get_state()
            self.assertEqual(state.control_kind, "continuous_admittance")
            self.assertEqual(
                state.direct_force_phase.value,
                "continuous_admittance",
            )
        finally:
            service.close()


class TactileObservationFilterTests(unittest.TestCase):
    def test_factory_mapping_treats_either_normal_sign_as_compression(self):
        calibration = SensorForceCalibration(
            serial_number="LEFT",
            validated=True,
            normal_axis=2,
            force_bias_raw=(0.0, 0.0, 0.1),
            force_scale_n_per_raw=(1.0, 1.0, 1.0),
            normal_force_absolute=True,
        )
        sample = TactileSample(
            sensor_id="LEFT",
            frame_seq=0,
            host_timestamp_ns=1_000_000_000,
            sensor_timestamp_s=1.0,
            outputs={TactileOutput.FORCE_RESULTANT: np.asarray([0.0, 0.0, -1.9])},
            inference_backend=InferenceBackend.DISABLED,
        )

        observation = TactileObservationFilter(
            calibration, TactileControllerConfig()
        ).update(sample)

        self.assertAlmostEqual(observation.instant_normal_force_n, 2.0)

    def test_marker_motion_and_entropy_contribute_to_slip_probability(self):
        calibration = SensorForceCalibration(
            serial_number="LEFT",
            validated=True,
            normal_axis=2,
            force_bias_raw=(0.0, 0.0, 0.0),
            force_scale_n_per_raw=(1.0, 1.0, 1.0),
        )
        config = TactileControllerConfig(
            slip_marker_speed_start=0.1,
            slip_marker_speed_full=1.0,
            slip_entropy_rate_start=0.01,
            slip_entropy_rate_full=0.1,
        )
        filter_ = TactileObservationFilter(calibration, config)
        initial_markers = np.zeros((2, 2, 2), dtype=np.float64)
        moved_markers = np.asarray(
            [[[0.0, 0.0], [0.1, 0.0]], [[1.0, 0.0], [3.0, 0.0]]],
            dtype=np.float64,
        )

        def sample(frame_seq, timestamp_ns, markers):
            return TactileSample(
                sensor_id="LEFT",
                frame_seq=frame_seq,
                host_timestamp_ns=timestamp_ns,
                sensor_timestamp_s=None,
                outputs={
                    TactileOutput.FORCE_RESULTANT: np.asarray(
                        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
                    ),
                    TactileOutput.MARKER_2D: markers,
                },
                inference_backend=InferenceBackend.DISABLED,
            )

        filter_.update(sample(0, 1_000_000_000, initial_markers))
        observation = filter_.update(sample(1, 1_020_000_000, moved_markers))

        self.assertGreater(observation.marker_speed, 0.0)
        self.assertGreater(observation.marker_entropy_rate, 0.0)
        self.assertGreater(observation.slip_probability, 0.0)


class PublicGripperTactileApiTests(unittest.TestCase):
    def test_admittance_api_applies_profile_with_keyword_override(self):
        class Service:
            config = AdmittanceConfig()

            def get_admittance_config(self):
                return self.config

            def configure_admittance(self, config):
                self.config = config
                return config

        gripper = Gripper.__new__(Gripper)
        gripper._tactile_service = Service()

        configured = gripper.configure_admittance(
            AdmittanceProfile.TWEEZER,
            contact_damping=18.0,
        )

        self.assertEqual(configured.contact_damping, 18.0)
        self.assertEqual(configured.force_gain, 320.0)
        self.assertEqual(gripper.get_admittance_config(), configured)

    def test_admittance_partial_update_retains_loaded_values(self):
        class Service:
            config = AdmittanceConfig(force_gain=275.0, max_close_speed=42.0)

            def get_admittance_config(self):
                return self.config

            def configure_admittance(self, config):
                self.config = config
                return config

        gripper = Gripper.__new__(Gripper)
        gripper._tactile_service = Service()

        configured = gripper.configure_admittance(contact_damping=12.0)

        self.assertEqual(configured.force_gain, 275.0)
        self.assertEqual(configured.max_close_speed, 42.0)
        self.assertEqual(configured.contact_damping, 12.0)

    def test_slip_configuration_has_a_separate_public_api(self):
        class Service:
            config = SlipControlConfig()

            def get_slip_control_config(self):
                return self.config

            def configure_slip_control(self, config):
                self.config = config
                return config

        gripper = Gripper.__new__(Gripper)
        gripper._tactile_service = Service()

        configured = gripper.configure_slip_control(
            target_multiplier=1.5,
            persistence=0.4,
        )

        self.assertEqual(configured.target_multiplier, 1.5)
        self.assertEqual(configured.persistence, 0.4)
        self.assertEqual(configured.motion_gate, 1.0)

    def test_grasp_api_forwards_position_force_and_default_speed(self):
        class Service:
            command = None

            def start_grasp(self, command):
                self.command = command

            def wait_for_result(self, timeout_s):
                return timeout_s

        gripper = Gripper.__new__(Gripper)
        gripper._tactile_service = Service()

        wait_timeout = gripper.grasp_tactile(
            target_opening_pct=25.0,
            target_force_n=1.5,
            max_force_n=3.0,
            timeout_s=4.0,
        )

        command = gripper._tactile_service.command
        self.assertEqual(command.target_opening_pct, 25.0)
        self.assertEqual(command.target_force_n, 1.5)
        self.assertEqual(command.max_force_n, 3.0)
        self.assertEqual(command.max_close_speed_pct_s, 20.0)
        self.assertEqual(wait_timeout, 5.0)

    def test_force_api_needs_only_target_and_timeout(self):
        class Service:
            command = None

            def start_force_grasp(self, command):
                self.command = command

            def wait_for_result(self, timeout_s):
                return timeout_s

        gripper = Gripper.__new__(Gripper)
        gripper._tactile_service = Service()

        wait_timeout = gripper.grasp_force(
            target_force_n=0.8,
            timeout_s=4.0,
        )

        command = gripper._tactile_service.command
        self.assertEqual(command.target_force_n, 0.8)
        self.assertFalse(command.adaptive_slip)
        self.assertEqual(wait_timeout, 5.0)

    def test_force_api_cancels_control_when_wait_is_interrupted(self):
        class Service:
            stop_reason = None

            def start_force_grasp(self, command):
                self.command = command

            def wait_for_result(self, timeout_s):
                raise KeyboardInterrupt

            def stop(self, reason):
                self.stop_reason = reason

        gripper = Gripper.__new__(Gripper)
        gripper._tactile_service = Service()

        with self.assertRaises(KeyboardInterrupt):
            gripper.grasp_force(target_force_n=0.3, timeout_s=4.0)

        self.assertEqual(gripper._tactile_service.stop_reason, "interrupted")


if __name__ == "__main__":
    unittest.main()
