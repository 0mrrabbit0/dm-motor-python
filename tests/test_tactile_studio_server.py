import json
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from dm_gripper import AdmittanceConfig

from apps.tactile_studio.backend.dm_gripper_studio.server import (
    ForceControlEngine,
    JsonEmitter,
    MotorEngine,
    StudioServer,
    StudioBackendConfig,
    TactileEngine,
    _vector_image,
    sample_payload,
)
from apps.tactile_studio.backend.dm_gripper_studio.simulation import SimulatedTactileSensor
from dm_gripper.core.tactile_models import (
    InferenceBackend,
    TactileOutput,
    TactileSample,
)
from dm_gripper.infrastructure.config.calibration import write_gripper_calibration


ROOT = Path(__file__).resolve().parent.parent


class TactileStudioProtocolTests(unittest.TestCase):
    def test_force_control_routes_direct_force_command_to_production_service(self):
        class Source:
            def __init__(self, sensor_id):
                self.sensor_id = sensor_id

        class Service:
            def __init__(self):
                self.command = None
                self.target = None
                self.admittance = AdmittanceConfig()

            def start_force_grasp(self, command):
                self.command = command

            def set_force(self, target):
                self.target = target

            def get_admittance_config(self):
                return self.admittance

            def configure_admittance(self, config):
                self.admittance = config
                return config

        engine = ForceControlEngine(
            [Source("LEFT"), Source("RIGHT")],
            JsonEmitter(),
            SimpleNamespace(),
            suspend_direct_tactile=lambda: None,
            restore_direct_tactile=lambda: None,
            tactile_config_path=lambda: ROOT / "tactile_control.json",
        )
        service = Service()
        engine._service = service

        with patch.object(threading.Thread, "start"):
            result = engine._execute(
                "force_grasp",
                {
                    "target_force_n": 0.3,
                    "timeout_s": 12.0,
                    "slip_control": True,
                    "tactile_failure_policy": "release",
                },
            )
        engine._execute("force_set_target", {"target_force_n": 0.4})
        configured = engine._execute(
            "force_configure_admittance",
            {"mass": 0.06, "contact_damping": 14.0},
        )

        self.assertEqual(result, {"started": True, "target_force_n": 0.3})
        self.assertEqual(service.command.target_force_n, 0.3)
        self.assertTrue(service.command.adaptive_slip)
        self.assertEqual(service.target, 0.4)
        self.assertEqual(configured["mass"], 0.06)
        self.assertEqual(configured["contact_damping"], 14.0)
        self.assertEqual(service.admittance.force_gain, 400.0)

    def test_studio_rejects_manual_motor_command_during_force_control(self):
        config = StudioBackendConfig(
            history_seconds=12.0,
            record_directory=None,
            max_frames=0,
            paced_source=False,
            adapter_serial=None,
            can_id=1,
            master_id=17,
            calibration_path=None,
        )
        server = StudioServer([], config)
        server._force._service = SimpleNamespace(
            get_state=lambda: SimpleNamespace(
                lifecycle=SimpleNamespace(value="active")
            )
        )

        with (
            patch.object(server._motor, "post") as motor_post,
            patch.object(server._emitter, "emit") as emit,
        ):
            server.dispatch(
                {
                    "action": "move_pct",
                    "arguments": {"value": 50},
                    "request_id": "manual-1",
                }
            )

        motor_post.assert_not_called()
        emit.assert_called_once_with(
            "action_result",
            request_id="manual-1",
            action="move_pct",
            ok=False,
            message="触觉恒力控制正在写入电机；请先停止或释放力控",
            result=None,
        )

    def test_tactile_calibration_writes_one_complete_active_config(self):
        class Source:
            def __init__(self, sensor_id):
                self.sensor_id = sensor_id
                self.outputs = (TactileOutput.DEPTH, TactileOutput.FORCE_RESULTANT)
                self.calibrations = 0

            def read(self):
                return None

            def calibrate_no_contact(self):
                self.calibrations += 1

        base = np.zeros((30, 3), dtype=np.float64)
        left_loaded = np.tile((0.01, 0.02, 0.6), (30, 1))
        right_loaded = np.tile((0.01, -0.5, 0.02), (30, 1))
        depth = np.zeros((30, 3), dtype=np.float64)
        left_depth = np.tile((0.0, -0.1, 0.3), (30, 1))
        right_depth = np.tile((0.0, -0.2, 0.4), (30, 1))
        stages = [
            (base, base, depth, depth),
            (left_loaded, base, left_depth, depth),
            (base, right_loaded, depth, right_depth),
            (base, base, depth, depth),
        ]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            template = root / "existing-tactile-control.json"
            template.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "left": {
                            "serial_number": "OLD_LEFT",
                            "validated": True,
                            "normal_axis": 2,
                            "force_bias_raw": [0.0, 0.0, 0.0],
                            "force_scale_n_per_raw": [1.0, 1.0, 1.0],
                        },
                        "right": {
                            "serial_number": "OLD_RIGHT",
                            "validated": True,
                            "normal_axis": 2,
                            "force_bias_raw": [0.0, 0.0, 0.0],
                            "force_scale_n_per_raw": [1.0, 1.0, 1.0],
                        },
                        "runtime": {"verified_max_force_n": 3.5},
                        "direct_force": {"force_gain_pct_s2_per_n": 275.0},
                    }
                ),
                encoding="utf-8",
            )
            config = StudioBackendConfig(
                history_seconds=12.0,
                record_directory=None,
                max_frames=0,
                paced_source=False,
                adapter_serial=None,
                can_id=1,
                master_id=17,
                calibration_path=None,
                tactile_config_path=template,
                tactile_calibration_directory=root,
            )
            left = Source("LEFT")
            right = Source("RIGHT")
            emitter = JsonEmitter()
            engine = TactileEngine([left, right], config, emitter)
            with (
                patch.object(emitter, "emit"),
                patch.object(
                    engine,
                    "_capture_calibration_stage",
                    side_effect=stages,
                ),
            ):
                engine._start_tactile_calibration(
                    {"left_serial": "LEFT", "right_serial": "RIGHT", "samples": 30}
                )
                engine._capture_tactile_calibration({"stage": "left", "samples": 30})
                engine._capture_tactile_calibration({"stage": "right", "samples": 30})
                result = engine._capture_tactile_calibration(
                    {"stage": "release", "samples": 30}
                )

            record_path = Path(result["record"]["path"])
            payload = json.loads(record_path.read_text(encoding="utf-8"))
            self.assertEqual(left.calibrations, 1)
            self.assertEqual(right.calibrations, 1)
            self.assertEqual(payload["left"]["normal_axis"], 2)
            self.assertEqual(payload["right"]["normal_axis"], 1)
            self.assertIn("runtime", payload)
            self.assertIn("direct_force", payload)
            self.assertEqual(payload["runtime"]["verified_max_force_n"], 3.5)
            self.assertEqual(
                payload["direct_force"]["force_gain_pct_s2_per_n"],
                275.0,
            )
            self.assertEqual(engine._active_tactile_config_path, record_path)
            self.assertEqual(
                json.loads((root / "active.json").read_text(encoding="utf-8"))[
                    "active_file"
                ],
                record_path.name,
            )

    def test_mechanical_calibration_creates_and_activates_a_unique_record(self):
        class Controller:
            def disable(self):
                pass

            def select_mechanism_for_calibration(self, mechanism):
                self.mechanism = mechanism

            def calibrate_auto(self, **_kwargs):
                pass

            def save_calibration(self, path):
                write_gripper_calibration(
                    path,
                    mechanism=self.mechanism,
                    angle_close=0.0,
                    angle_open=7.25,
                    stroke_mm=70.0,
                )

            def enable(self):
                pass

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = StudioBackendConfig(
                history_seconds=12.0,
                record_directory=None,
                max_frames=0,
                paced_source=False,
                adapter_serial="ADAPTER",
                can_id=1,
                master_id=17,
                calibration_path=None,
                calibration_directory=root,
            )
            emitter = JsonEmitter()
            engine = MotorEngine(config, emitter)
            engine._controller = Controller()
            with (
                patch.object(emitter, "emit"),
                patch.object(engine, "_state_snapshot", return_value={}),
            ):
                result = engine._calibrate(
                    mechanism="rack_and_pinion",
                    stroke_mm=70.0,
                )

            record = result["calibration_record"]
            record_path = Path(record["path"])
            self.assertEqual(record_path.parent, root)
            self.assertTrue(record_path.is_file())
            self.assertEqual(engine._active_calibration_path, record_path)
            self.assertEqual(
                json.loads((root / "active.json").read_text(encoding="utf-8"))[
                    "active_file"
                ],
                record_path.name,
            )

    def test_motor_commissioning_requires_disconnected_controller(self):
        config = StudioBackendConfig(
            history_seconds=12.0,
            record_directory=None,
            max_frames=0,
            paced_source=False,
            adapter_serial=None,
            can_id=3,
            master_id=19,
            calibration_path=ROOT / "gripper_calibration.json",
        )
        engine = MotorEngine(config, JsonEmitter())
        engine._controller = object()

        with self.assertRaisesRegex(RuntimeError, "请先断开"):
            engine._execute("commission_motor", {})

    def test_motor_commissioning_forwards_studio_ids_and_emits_result(self):
        config = StudioBackendConfig(
            history_seconds=12.0,
            record_directory=None,
            max_frames=0,
            paced_source=False,
            adapter_serial="ADAPTER",
            can_id=3,
            master_id=19,
            calibration_path=ROOT / "gripper_calibration.json",
        )
        emitter = JsonEmitter()
        engine = MotorEngine(config, emitter)

        class Result:
            def to_dict(self):
                return {"verified": True, "target_can_id": 3}

        with (
            patch.object(emitter, "emit") as emit,
            patch(
                "dm_gripper.runtime.maintenance.commission_damiao_motor",
                return_value=Result(),
            ) as commission,
        ):
            result = engine._execute("commission_motor", {})

        self.assertEqual(result, {"verified": True, "target_can_id": 3})
        commission.assert_called_once()
        self.assertEqual(commission.call_args.kwargs["target_can_id"], 3)
        self.assertEqual(commission.call_args.kwargs["target_master_id"], 19)
        self.assertEqual(commission.call_args.kwargs["adapter_serial"], "ADAPTER")
        self.assertTrue(
            any(
                call.args[0] == "motor_commissioning"
                and call.kwargs.get("phase") == "complete"
                for call in emit.call_args_list
            )
        )

    def test_calibration_requires_mechanism_from_the_page(self):
        config = StudioBackendConfig(
            history_seconds=12.0,
            record_directory=None,
            max_frames=0,
            paced_source=False,
            adapter_serial=None,
            can_id=1,
            master_id=17,
            calibration_path=ROOT / "gripper_calibration.json",
        )
        engine = MotorEngine(config, JsonEmitter())
        engine._controller = object()

        with self.assertRaisesRegex(ValueError, "标定前必须选择"):
            engine._execute("calibrate", {"stroke_mm": 50.0})

        with patch.object(engine, "_calibrate", return_value={}) as calibrate:
            engine._execute(
                "calibrate",
                {"mechanism": "lead_screw", "stroke_mm": 50.0},
            )
        calibrate.assert_called_once_with(
            mechanism="lead_screw",
            stroke_mm=50.0,
        )

    def test_slow_display_encoding_does_not_backpressure_acquisition(self):
        source = SimulatedTactileSensor("FAST")
        config = StudioBackendConfig(
            history_seconds=12.0,
            record_directory=None,
            max_frames=40,
            paced_source=False,
            adapter_serial=None,
            can_id=1,
            master_id=17,
            calibration_path=ROOT / "gripper_calibration.json",
        )
        emitter = JsonEmitter()
        engine = TactileEngine([source], config, emitter)

        def slow_payload(*_args, **_kwargs):
            time.sleep(0.02)
            return {"sensor_id": "FAST", "images": {}}

        started = time.monotonic()
        with (
            patch.object(emitter, "emit"),
            patch.object(emitter, "log"),
            patch(
                "apps.tactile_studio.backend.dm_gripper_studio.server.sample_payload",
                side_effect=slow_payload,
            ),
        ):
            engine.run()
        elapsed = time.monotonic() - started

        # Inline rendering would take at least 40 * 20 ms. The latest-frame
        # display worker lets acquisition finish without building a backlog.
        self.assertLess(elapsed, 0.35)

    def test_vector_image_scales_small_force_values_into_visible_arrows(self):
        force = np.zeros((8, 12, 3), dtype=np.float32)
        force[..., 0] = 0.02
        force[..., 1] = -0.01
        sample = TactileSample(
            sensor_id="LEFT",
            frame_seq=1,
            host_timestamp_ns=1,
            sensor_timestamp_s=0.0,
            outputs={
                TactileOutput.RECTIFY: np.zeros((240, 360, 3), dtype=np.uint8),
                TactileOutput.FORCE: force,
            },
        )

        image = _vector_image(sample)

        self.assertIsNotNone(image)
        assert image is not None
        arrow_pixels = (
            (image[..., 2] > 220)
            & (image[..., 1] > 170)
            & (image[..., 0] < 130)
        )
        self.assertGreater(int(np.count_nonzero(arrow_pixels)), 200)

    def test_sample_payload_contains_images_force_and_metadata(self):
        rows, columns = 8, 12
        marker_y, marker_x = np.mgrid[0:rows, 0:columns]
        sample = TactileSample(
            sensor_id="LEFT",
            frame_seq=7,
            host_timestamp_ns=1,
            sensor_timestamp_s=1.25,
            outputs={
                TactileOutput.RECTIFY: np.zeros((24, 36, 3), dtype=np.uint8),
                TactileOutput.DEPTH: np.linspace(
                    0, 1, rows * columns, dtype=np.float32
                ).reshape(rows, columns),
                TactileOutput.FORCE: np.dstack(
                    (
                        np.full((rows, columns), 0.1, dtype=np.float32),
                        np.full((rows, columns), -0.1, dtype=np.float32),
                        np.linspace(-1, 1, rows * columns, dtype=np.float32).reshape(
                            rows, columns
                        ),
                    )
                ),
                TactileOutput.MARKER_2D: np.stack(
                    (marker_x, marker_y), axis=-1
                ).astype(np.float32),
                TactileOutput.FORCE_RESULTANT: np.arange(6, dtype=np.float32),
            },
            inference_backend=InferenceBackend.CUDA,
        )

        payload = sample_payload(sample, 29.75)

        self.assertEqual(payload["sensor_id"], "LEFT")
        self.assertEqual(payload["frame_seq"], 7)
        self.assertEqual(payload["backend"], "cuda")
        self.assertEqual(payload["force_resultant"], [0, 1, 2, 3, 4, 5])
        for mode in ("rectify", "depth", "force", "vectors"):
            self.assertTrue(
                payload["images"][mode].startswith("data:image/jpeg;base64,"),
                mode,
            )

    def test_sample_payload_encodes_only_the_selected_visual_mode(self):
        sample = TactileSample(
            sensor_id="LEFT",
            frame_seq=3,
            host_timestamp_ns=1,
            sensor_timestamp_s=0.1,
            outputs={
                TactileOutput.RECTIFY: np.zeros((24, 36, 3), dtype=np.uint8),
                TactileOutput.DEPTH: np.ones((8, 12), dtype=np.float32),
            },
        )

        payload = sample_payload(sample, 42.0, "depth")

        self.assertEqual(payload["image_mode"], "depth")
        self.assertIsNotNone(payload["images"]["depth"])
        self.assertIsNone(payload["images"]["rectify"])
        self.assertIsNone(payload["images"]["force"])
        self.assertIsNone(payload["images"]["vectors"])

    def test_mock_backend_streams_json_events_and_shuts_down(self):
        environment = os.environ.copy()
        environment["PYTHONPATH"] = str(ROOT / "src")
        process = subprocess.Popen(
            (
                sys.executable,
                str(ROOT / "apps/tactile_studio/launch.py"),
                "--backend",
                "--mock",
                "--mock-sensors",
                "2",
                "--inference",
            ),
            cwd=ROOT,
            env=environment,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        events: queue.Queue[dict] = queue.Queue()
        stderr_lines = []
        assert process.stdout is not None
        assert process.stderr is not None
        stdout_reader = threading.Thread(
            target=lambda: [events.put(json.loads(line)) for line in process.stdout],
            daemon=True,
        )
        stderr_reader = threading.Thread(
            target=lambda: stderr_lines.extend(process.stderr),
            daemon=True,
        )
        stdout_reader.start()
        stderr_reader.start()
        event_types = set()
        frame_event = None
        try:
            for _ in range(12):
                event = events.get(timeout=5)
                event_types.add(event["type"])
                if event["type"] == "tactile_frame":
                    frame_event = event
                if "backend_ready" in event_types and "tactile_frame" in event_types:
                    break
            self.assertIn("backend_ready", event_types)
            self.assertIn("tactile_frame", event_types)
            assert frame_event is not None
            self.assertEqual(len(frame_event["sensors"]), 2)
            for sensor in frame_event["sensors"]:
                self.assertEqual(sensor["image_mode"], "rectify")
                self.assertTrue(sensor["images"]["rectify"])
                for mode in ("depth", "force", "vectors"):
                    self.assertIsNone(sensor["images"][mode])
            assert process.stdin is not None
            process.stdin.write(
                '{"action":"set_visual_mode","arguments":{"mode":"force"}}\n'
            )
            process.stdin.flush()
            force_event = None
            for _ in range(8):
                event = events.get(timeout=5)
                if (
                    event["type"] == "tactile_frame"
                    and event["sensors"][0]["image_mode"] == "force"
                ):
                    force_event = event
                    break
            self.assertIsNotNone(force_event)
            assert force_event is not None
            for sensor in force_event["sensors"]:
                self.assertTrue(sensor["images"]["force"])
                self.assertIsNone(sensor["images"]["rectify"])
            process.stdin.write('{"action":"shutdown"}\n')
            process.stdin.flush()
            process.wait(timeout=5)
            self.assertEqual(process.returncode, 0)
            self.assertFalse(stderr_lines)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=2)
            if process.stdin is not None:
                process.stdin.close()
            stdout_reader.join(timeout=1)
            stderr_reader.join(timeout=1)
            if process.stdout is not None:
                process.stdout.close()
            if process.stderr is not None:
                process.stderr.close()


if __name__ == "__main__":
    unittest.main()
