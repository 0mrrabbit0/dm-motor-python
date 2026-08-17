import json
import signal
import tempfile
import unittest
from enum import Enum
from pathlib import Path

import numpy as np

from apps.tactile_studio.backend.dm_gripper_studio.simulation import SimulatedTactileSensor
from dm_gripper.hal.tactile.xense.validation import validate_output
from dm_gripper.hal.tactile.xense.sensor import DualXenseReader, XenseSensor
from dm_gripper.application.recording import TactileRecorder, TactileReplay
from dm_gripper.core.errors import (
    TactileDeviceError,
    TactileErrorCode,
    TactileFrameError,
    TactileRecordingError,
)
from dm_gripper.core.tactile_models import (
    InferenceBackend,
    TactileDeviceState,
    TactileOutput,
)


class _FakeOutputType(Enum):
    Rectify = 1
    Depth = 3
    ForceResultant = 16
    TimeStamp = 17


class _FakeSensorInstance:
    OutputType = _FakeOutputType

    def __init__(self):
        self.released = False
        self.calibration_count = 0
        self.export_calls = []

    def selectSensorInfo(self, *outputs):
        values = []
        for output in outputs:
            if output is _FakeOutputType.Rectify:
                values.append(np.zeros((24, 32, 3), dtype=np.uint8))
            elif output is _FakeOutputType.Depth:
                values.append(np.ones((24, 32), dtype=np.float32))
            elif output is _FakeOutputType.ForceResultant:
                values.append(np.arange(6, dtype=np.float32))
            elif output is _FakeOutputType.TimeStamp:
                values.append(12.5)
        return values[0] if len(values) == 1 else tuple(values)

    def calibrateSensor(self):
        self.calibration_count += 1

    def exportRuntimeConfig(self, save_dir, binary=False):
        self.export_calls.append((Path(save_dir), binary))

    def release(self):
        self.released = True


class _FakeSensorClass:
    OutputType = _FakeOutputType
    created = []

    @staticmethod
    def scanSerialNumber():
        return {"RIGHT002": 5, "LEFT001": 3}

    @classmethod
    def create(cls, serial, **kwargs):
        instance = _FakeSensorInstance()
        cls.created.append((serial, kwargs, instance))
        return instance


class _BadFrameSensorClass(_FakeSensorClass):
    @classmethod
    def create(cls, serial, **kwargs):
        instance = _FakeSensorInstance()
        instance.selectSensorInfo = lambda *outputs: (np.zeros((2, 2)), 1.0)
        return instance


class _FlakySensorClass(_FakeSensorClass):
    attempts = 0

    @classmethod
    def create(cls, serial, **kwargs):
        cls.attempts += 1
        if cls.attempts < 2:
            raise RuntimeError("injected open failure")
        return super().create(serial, **kwargs)


class _SignalChangingSensorClass(_FakeSensorClass):
    handler = None

    @classmethod
    def create(cls, serial, **kwargs):
        signal.signal(signal.SIGINT, cls.handler)
        return super().create(serial, **kwargs)


class _SignalChangingFailingSensorClass(_SignalChangingSensorClass):
    @classmethod
    def create(cls, serial, **kwargs):
        signal.signal(signal.SIGINT, cls.handler)
        raise RuntimeError("camera open failed")


class TactileModelTests(unittest.TestCase):
    def test_validation_rejects_non_finite_frame(self):
        frame = np.zeros((2, 2), dtype=np.float32)
        frame[0, 0] = np.nan

        with self.assertRaises(TactileFrameError) as context:
            validate_output(TactileOutput.DEPTH, frame)

        self.assertEqual(context.exception.code, TactileErrorCode.INVALID_FRAME)

    def test_sample_arrays_are_read_only_and_missing_outputs_are_none(self):
        with SimulatedTactileSensor() as sensor:
            sample = sensor.read()

        self.assertFalse(sample.rectify.flags.writeable)
        self.assertIsNone(sample.depth)
        self.assertFalse(sample.has(TactileOutput.DEPTH))
        self.assertEqual(sample.inference_backend, InferenceBackend.DISABLED)


class XenseAdapterTests(unittest.TestCase):
    def setUp(self):
        _FakeSensorClass.created.clear()
        _FlakySensorClass.attempts = 0

    def test_enumerate_returns_stable_serial_order(self):
        devices = XenseSensor.enumerate(sensor_class=_FakeSensorClass)

        self.assertEqual([device.serial_number for device in devices], ["LEFT001", "RIGHT002"])
        self.assertEqual([device.camera_id for device in devices], [3, 5])

    def test_default_open_disables_inference_and_reads_one_frame(self):
        clock_values = iter((1_000_000_000, 1_010_000_000))
        sensor = XenseSensor(
            "LEFT001",
            sensor_class=_FakeSensorClass,
            monotonic_ns=lambda: next(clock_values),
        )

        with sensor:
            sample = sensor.read()
            health = sensor.health()

        serial, kwargs, instance = _FakeSensorClass.created[-1]
        self.assertEqual(serial, "LEFT001")
        self.assertTrue(kwargs["disable_infer"])
        self.assertEqual(sample.sensor_timestamp_s, 12.5)
        self.assertEqual(sample.rectify.shape, (24, 32, 3))
        self.assertEqual(sample.valid_outputs, {TactileOutput.RECTIFY, TactileOutput.TIMESTAMP})
        self.assertEqual(health.state, TactileDeviceState.OPEN)
        self.assertEqual(health.frames_read, 1)
        self.assertTrue(instance.released)

    def test_open_restores_python_sigint_handler(self):
        original_handler = signal.getsignal(signal.SIGINT)
        _SignalChangingSensorClass.handler = lambda signum, frame: None
        sensor = XenseSensor("LEFT001", sensor_class=_SignalChangingSensorClass)

        try:
            sensor.open()
            self.assertEqual(signal.getsignal(signal.SIGINT), original_handler)
        finally:
            sensor.close()
            signal.signal(signal.SIGINT, original_handler)

    def test_failed_open_restores_python_sigint_handler(self):
        original_handler = signal.getsignal(signal.SIGINT)
        _SignalChangingFailingSensorClass.handler = lambda signum, frame: None
        sensor = XenseSensor(
            "LEFT001",
            sensor_class=_SignalChangingFailingSensorClass,
        )

        try:
            with self.assertRaisesRegex(TactileDeviceError, "camera open failed"):
                sensor.open()
            self.assertEqual(signal.getsignal(signal.SIGINT), original_handler)
        finally:
            signal.signal(signal.SIGINT, original_handler)

    def test_optional_outputs_are_requested_in_one_call(self):
        outputs = (
            TactileOutput.RECTIFY,
            TactileOutput.DEPTH,
            TactileOutput.FORCE_RESULTANT,
        )
        with XenseSensor(
            "LEFT001",
            outputs=outputs,
            disable_infer=False,
            sensor_class=_FakeSensorClass,
        ) as sensor:
            sample = sensor.read()

        self.assertEqual(sample.depth.shape, (24, 32))
        self.assertEqual(sample.force_resultant.shape, (6,))
        self.assertTrue(sample.has(TactileOutput.TIMESTAMP))

    def test_output_selection_can_change_between_reads(self):
        with XenseSensor(
            "LEFT001",
            outputs=(TactileOutput.RECTIFY,),
            disable_infer=False,
            sensor_class=_FakeSensorClass,
        ) as sensor:
            surface = sensor.read()
            sensor.set_outputs((TactileOutput.DEPTH,))
            depth = sensor.read()

        self.assertIsNotNone(surface.rectify)
        self.assertIsNone(surface.depth)
        self.assertIsNone(depth.rectify)
        self.assertIsNotNone(depth.depth)
        self.assertEqual(
            sensor.outputs,
            (TactileOutput.DEPTH, TactileOutput.TIMESTAMP),
        )

    def test_inferred_output_requires_inference_enabled(self):
        with self.assertRaises(ValueError):
            XenseSensor(
                "LEFT001",
                outputs=(TactileOutput.RECTIFY, TactileOutput.DEPTH),
                sensor_class=_FakeSensorClass,
            )

    def test_calibration_and_runtime_export_delegate_to_sdk(self):
        sensor = XenseSensor("LEFT001", sensor_class=_FakeSensorClass)
        with sensor:
            sensor.calibrate_no_contact()
            sensor.export_runtime_config("runtime", binary=True)

        instance = _FakeSensorClass.created[-1][2]
        self.assertEqual(instance.calibration_count, 1)
        self.assertEqual(instance.export_calls, [(Path("runtime"), True)])

    def test_invalid_sdk_frame_is_rejected(self):
        sensor = XenseSensor("LEFT001", sensor_class=_BadFrameSensorClass)
        with sensor:
            with self.assertRaises(TactileFrameError):
                sensor.read()
            self.assertEqual(sensor.health().state, TactileDeviceState.FAULT)

    def test_reconnect_retries_after_open_failure(self):
        sensor = XenseSensor("LEFT001", sensor_class=_FlakySensorClass)

        sensor.reconnect(attempts=2, delay_s=0)

        self.assertTrue(sensor.is_open)
        self.assertEqual(_FlakySensorClass.attempts, 2)
        sensor.close()

    def test_dual_reader_rejects_same_serial(self):
        sensor = XenseSensor("LEFT001", sensor_class=_FakeSensorClass)
        with self.assertRaises(ValueError):
            DualXenseReader(sensor, sensor)


class RecordingTests(unittest.TestCase):
    def test_mock_recording_round_trip(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary) / "recording"
            with SimulatedTactileSensor("MOCK_A") as sensor:
                with TactileRecorder(directory, sensor_id=sensor.sensor_id) as recorder:
                    expected = [sensor.read() for _ in range(3)]
                    for sample in expected:
                        recorder.record(sample)

            manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
            self.assertTrue(manifest["complete"])
            self.assertEqual(manifest["frame_count"], 3)

            with TactileReplay(directory) as replay:
                actual = [replay.read() for _ in range(3)]
                with self.assertRaises(TactileRecordingError) as context:
                    replay.read()

            self.assertEqual(context.exception.code, TactileErrorCode.REPLAY_EXHAUSTED)
            for before, after in zip(expected, actual, strict=True):
                self.assertEqual(before.sensor_id, after.sensor_id)
                self.assertEqual(before.frame_seq, after.frame_seq)
                self.assertEqual(before.sensor_timestamp_s, after.sensor_timestamp_s)
                np.testing.assert_array_equal(before.rectify, after.rectify)

    def test_recorder_rejects_wrong_sensor(self):
        with tempfile.TemporaryDirectory() as temporary:
            with SimulatedTactileSensor("OTHER") as sensor:
                sample = sensor.read()
            with TactileRecorder(temporary, sensor_id="EXPECTED") as recorder:
                with self.assertRaises(TactileRecordingError):
                    recorder.record(sample)


if __name__ == "__main__":
    unittest.main()
