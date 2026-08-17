import json
import os
import queue
import subprocess
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from apps.tactile_studio.backend.dm_gripper_studio.server import (
    JsonEmitter,
    MotorEngine,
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


ROOT = Path(__file__).resolve().parent.parent


class TactileStudioProtocolTests(unittest.TestCase):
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
