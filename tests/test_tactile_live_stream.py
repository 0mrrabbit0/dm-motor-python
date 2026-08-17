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

import numpy as np

from dm_gripper.core.tactile_models import (
    InferenceBackend,
    TactileOutput,
    TactileSample,
)
from dm_gripper.presentation.live_stream import (
    TactileStreamPublisher,
    TactileStreamSubscriber,
)


ROOT = Path(__file__).resolve().parent.parent


class TactileLiveStreamTests(unittest.TestCase):
    def test_default_encoder_uses_the_presentation_payload(self):
        sample = TactileSample(
            sensor_id="LEFT",
            frame_seq=7,
            host_timestamp_ns=time.monotonic_ns(),
            sensor_timestamp_s=None,
            outputs={
                TactileOutput.RECTIFY: np.zeros((8, 12, 3), dtype=np.uint8),
                TactileOutput.FORCE_RESULTANT: np.asarray(
                    (0.0, 0.0, 0.4, 0.0, 0.0, 0.0), dtype=np.float32
                ),
            },
            inference_backend=InferenceBackend.CUDA,
        )

        payloads = TactileStreamPublisher()._encode_samples(
            (sample,), {"LEFT": 30.0}, "rectify"
        )

        self.assertEqual(payloads[0]["sensor_id"], "LEFT")
        self.assertEqual(payloads[0]["frame_seq"], 7)
        self.assertTrue(payloads[0]["images"]["rectify"].startswith("data:image/jpeg"))

    def test_observer_receives_frames_without_opening_a_tactile_source(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "tactile.sock"

            def encode(samples, rates, mode):
                return [
                    {
                        "sensor_id": sample.sensor_id,
                        "frame_seq": sample.frame_seq,
                        "fps": rates[sample.sensor_id],
                        "image_mode": mode,
                        "images": {mode: f"encoded-{sample.frame_seq}"},
                    }
                    for sample in samples
                ]

            mode_changes = []
            publisher = TactileStreamPublisher(
                path,
                encoder=encode,
                on_visual_modes_changed=mode_changes.append,
            )
            subscriber = TactileStreamSubscriber(path, visual_mode="depth")
            publisher.start()
            try:
                subscriber.connect()
                self.assertEqual(publisher.client_count, 1)
                self.assertIn(frozenset(("depth",)), mode_changes)
                publisher.publish(
                    (
                        SimpleNamespace(sensor_id="LEFT", frame_seq=17),
                        SimpleNamespace(sensor_id="RIGHT", frame_seq=18),
                    )
                )

                message = subscriber.read()

                self.assertEqual(message["protocol"], 1)
                self.assertEqual(
                    [sensor["sensor_id"] for sensor in message["sensors"]],
                    ["LEFT", "RIGHT"],
                )
                self.assertEqual(message["sensors"][0]["image_mode"], "depth")
                self.assertEqual(
                    message["sensors"][0]["images"]["depth"],
                    "encoded-17",
                )
            finally:
                subscriber.close()
                publisher.close()
            self.assertFalse(path.exists())
            self.assertEqual(mode_changes[-1], frozenset())

    def test_only_one_process_can_publish_the_user_stream(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "tactile.sock"
            first = TactileStreamPublisher(path, encoder=lambda *_: [])
            second = TactileStreamPublisher(path, encoder=lambda *_: [])
            first.start()
            try:
                with self.assertRaisesRegex(RuntimeError, "already active"):
                    second.start()
            finally:
                second.close()
                first.close()

    def test_encoding_time_does_not_get_added_to_the_frame_interval(self):
        """An 8 ms encoder should still leave the stream close to 40 fps.

        This guards against scheduling the next frame 25 ms *after* encoding,
        which capped this case near 30 fps instead of the configured 40 fps.
        """
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "tactile.sock"

            def encode(samples, rates, mode):
                time.sleep(0.008)
                return [
                    {
                        "sensor_id": sample.sensor_id,
                        "frame_seq": sample.frame_seq,
                        "fps": rates[sample.sensor_id],
                        "image_mode": mode,
                        "images": {mode: "encoded"},
                    }
                    for sample in samples
                ]

            publisher = TactileStreamPublisher(path, max_fps=40.0, encoder=encode)
            subscriber = TactileStreamSubscriber(path, visual_mode="depth")
            stop = threading.Event()

            def produce() -> None:
                sequence = 0
                while not stop.is_set():
                    publisher.publish(
                        (SimpleNamespace(sensor_id="LEFT", frame_seq=sequence),)
                    )
                    sequence += 1
                    time.sleep(0.002)

            publisher.start()
            producer = threading.Thread(target=produce, daemon=True)
            try:
                subscriber.connect()
                producer.start()
                subscriber.read(timeout_s=1.0)
                started = time.monotonic()
                frames = 0
                while time.monotonic() - started < 1.0:
                    subscriber.read(timeout_s=0.2)
                    frames += 1
                elapsed = time.monotonic() - started

                self.assertGreaterEqual(frames / elapsed, 34.0)
            finally:
                stop.set()
                subscriber.close()
                publisher.close()
                producer.join(timeout=1.0)

    def test_studio_backend_relays_an_existing_program_stream(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "tactile.sock"

            def encode(samples, rates, mode):
                return [
                    {
                        "sensor_id": sample.sensor_id,
                        "frame_seq": sample.frame_seq,
                        "age_ms": 0.0,
                        "fps": rates[sample.sensor_id],
                        "backend": "cpu",
                        "inference_error": None,
                        "outputs": ["Rectify", "ForceResultant"],
                        "force_resultant": [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                        "image_mode": mode,
                        "images": {
                            "rectify": "data:image/jpeg;base64,AA==",
                            "depth": None,
                            "force": None,
                            "vectors": None,
                        },
                    }
                    for sample in samples
                ]

            publisher = TactileStreamPublisher(path, encoder=encode)
            publisher.start()
            environment = os.environ.copy()
            environment["PYTHONPATH"] = str(ROOT / "src")
            environment["DM_TACTILE_STREAM_PATH"] = str(path)
            process = subprocess.Popen(
                (
                    sys.executable,
                    str(ROOT / "apps/tactile_studio/launch.py"),
                    "--backend",
                    "--observe",
                ),
                cwd=ROOT,
                env=environment,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            events: queue.Queue[dict] = queue.Queue()
            assert process.stdout is not None
            reader = threading.Thread(
                target=lambda: [events.put(json.loads(line)) for line in process.stdout],
                daemon=True,
            )
            reader.start()
            try:
                deadline = time.monotonic() + 5.0
                while publisher.client_count == 0 and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(publisher.client_count, 1)
                publisher.publish((SimpleNamespace(sensor_id="LEFT", frame_seq=31),))
                frame = None
                while time.monotonic() < deadline:
                    event = events.get(timeout=max(0.1, deadline - time.monotonic()))
                    if event["type"] == "tactile_frame":
                        frame = event
                        break
                self.assertIsNotNone(frame)
                assert frame is not None
                self.assertEqual(frame["sensors"][0]["frame_seq"], 31)
                assert process.stdin is not None
                process.stdin.write('{"action":"shutdown"}\n')
                process.stdin.flush()
                process.wait(timeout=5)
                self.assertEqual(process.returncode, 0)
                assert process.stderr is not None
                self.assertEqual(process.stderr.read(), "")
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=2)
                publisher.close()
                if process.stdin is not None:
                    process.stdin.close()
                reader.join(timeout=1)
                if process.stdout is not None:
                    process.stdout.close()
                if process.stderr is not None:
                    process.stderr.close()


if __name__ == "__main__":
    unittest.main()
