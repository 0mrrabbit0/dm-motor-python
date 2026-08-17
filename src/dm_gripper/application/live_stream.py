"""Local, read-only live stream for observing an active tactile program.

The process performing force control remains the sole owner of the Xense
devices.  It publishes only the newest display frame over a user-private Unix
socket; desktop viewers subscribe without opening the cameras themselves.
"""

from __future__ import annotations

import json
import os
import socket
import struct
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable, Sequence


STREAM_PROTOCOL = 1
STREAM_MODES = ("rectify", "depth", "force", "vectors")
_HEADER = struct.Struct("!I")
_MAX_MESSAGE_BYTES = 64 * 1024 * 1024


def default_tactile_stream_path() -> Path:
    """Return the per-user socket used by tactile producers and observers."""
    configured = os.environ.get("DM_TACTILE_STREAM_PATH")
    if configured:
        return Path(configured).expanduser()
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    base = Path(runtime) if runtime else Path("/tmp")
    return base / f"dm-tactile-{os.getuid()}.sock"


def _encode_message(message: dict[str, Any]) -> bytes:
    payload = json.dumps(
        message,
        ensure_ascii=False,
        separators=(",", ":"),
    ).encode("utf-8")
    if len(payload) > _MAX_MESSAGE_BYTES:
        raise ValueError(f"tactile stream message is too large: {len(payload)} bytes")
    return _HEADER.pack(len(payload)) + payload


def _recv_exact(connection: socket.socket, size: int) -> bytes:
    chunks: list[bytes] = []
    remaining = size
    while remaining:
        chunk = connection.recv(remaining)
        if not chunk:
            raise ConnectionError("tactile stream closed")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _recv_payload(connection: socket.socket) -> bytes:
    length = _HEADER.unpack(_recv_exact(connection, _HEADER.size))[0]
    if length <= 0 or length > _MAX_MESSAGE_BYTES:
        raise ValueError(f"invalid tactile stream message length: {length}")
    return _recv_exact(connection, length)


def _recv_message(connection: socket.socket) -> dict[str, Any]:
    message = json.loads(_recv_payload(connection).decode("utf-8"))
    if not isinstance(message, dict):
        raise ValueError("tactile stream message must be an object")
    return message


class _FrameRate:
    def __init__(self) -> None:
        self._timestamps: deque[float] = deque(maxlen=60)

    def update(self, now: float) -> float:
        self._timestamps.append(now)
        if len(self._timestamps) < 2:
            return 0.0
        elapsed = self._timestamps[-1] - self._timestamps[0]
        return 0.0 if elapsed <= 0 else (len(self._timestamps) - 1) / elapsed


class TactileStreamPublisher:
    """Publish latest-only visual payloads without blocking acquisition."""

    def __init__(
        self,
        path: str | Path | None = None,
        *,
        max_fps: float = 40.0,
        encoder: Callable[[Sequence[Any], dict[str, float], str], list[dict[str, Any]]]
        | None = None,
        on_visual_modes_changed: Callable[[frozenset[str]], None] | None = None,
    ) -> None:
        if max_fps <= 0:
            raise ValueError("max_fps must be positive")
        self.path = Path(path) if path is not None else default_tactile_stream_path()
        self.max_fps = float(max_fps)
        self._encoder = encoder
        self._on_visual_modes_changed = on_visual_modes_changed
        self._listener: socket.socket | None = None
        self._owns_path = False
        self._clients: dict[socket.socket, str] = {}
        self._clients_lock = threading.Lock()
        self._condition = threading.Condition()
        self._latest: tuple[Any, ...] | None = None
        self._rates: dict[str, _FrameRate] = {}
        self._running = False
        self._accept_thread: threading.Thread | None = None
        self._broadcast_thread: threading.Thread | None = None

    @property
    def client_count(self) -> int:
        with self._clients_lock:
            return len(self._clients)

    def start(self) -> None:
        if self._running:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            probe.settimeout(0.1)
            try:
                probe.connect(str(self.path))
            except OSError:
                self.path.unlink(missing_ok=True)
            else:
                raise RuntimeError(f"tactile stream is already active: {self.path}")
            finally:
                probe.close()
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            listener.bind(str(self.path))
            self._owns_path = True
            os.chmod(self.path, 0o600)
            listener.listen(4)
            listener.settimeout(0.2)
        except Exception:
            listener.close()
            if self._owns_path:
                self.path.unlink(missing_ok=True)
                self._owns_path = False
            raise
        self._listener = listener
        self._running = True
        self._accept_thread = threading.Thread(
            target=self._accept_loop,
            name="tactile-stream-accept",
            daemon=True,
        )
        self._broadcast_thread = threading.Thread(
            target=self._broadcast_loop,
            name="tactile-stream-publish",
            daemon=True,
        )
        self._accept_thread.start()
        self._broadcast_thread.start()

    def publish(self, samples: Sequence[Any]) -> None:
        """Replace the pending frame and return immediately."""
        if not self._running or not samples:
            return
        with self._clients_lock:
            if not self._clients:
                return
        with self._condition:
            self._latest = tuple(samples)
            self._condition.notify()

    def _accept_loop(self) -> None:
        assert self._listener is not None
        while self._running:
            try:
                client, _ = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                client.settimeout(1.0)
                hello = _recv_message(client)
                if hello.get("type") != "subscribe":
                    raise ValueError("first tactile stream message must subscribe")
                if int(hello.get("protocol", -1)) != STREAM_PROTOCOL:
                    raise ValueError("unsupported tactile stream protocol")
                mode = str(hello.get("visual_mode", "rectify"))
                if mode not in STREAM_MODES:
                    raise ValueError(f"unsupported visual mode: {mode}")
                client.settimeout(0.5)
                with self._clients_lock:
                    self._clients[client] = mode
                self._notify_visual_modes()
                client.sendall(
                    _encode_message(
                        {
                            "type": "subscribed",
                            "protocol": STREAM_PROTOCOL,
                            "visual_mode": mode,
                        }
                    )
                )
            except Exception:
                with self._clients_lock:
                    self._clients.pop(client, None)
                self._notify_visual_modes()
                client.close()

    def _notify_visual_modes(self) -> None:
        if self._on_visual_modes_changed is None:
            return
        with self._clients_lock:
            modes = frozenset(self._clients.values())
        try:
            self._on_visual_modes_changed(modes)
        except Exception:
            # Display selection must remain non-critical to acquisition.
            pass

    def _encode_samples(
        self,
        samples: Sequence[Any],
        rates: dict[str, float],
        mode: str,
    ) -> list[dict[str, Any]]:
        if self._encoder is not None:
            return self._encoder(samples, rates, mode)
        # Import lazily so force-control users without an attached viewer never
        # pay the OpenCV display-encoding cost.
        from .stream_payload import sample_payload

        return [
            sample_payload(
                sample,
                rates.get(str(sample.sensor_id), 0.0),
                mode,
                image_quality=78,
            )
            for sample in samples
        ]

    def _broadcast_loop(self) -> None:
        interval = 1.0 / self.max_fps
        next_frame = 0.0
        while self._running:
            with self._condition:
                while self._running:
                    if self._latest is None:
                        self._condition.wait(timeout=0.2)
                        continue
                    remaining = next_frame - time.monotonic()
                    if remaining > 0:
                        self._condition.wait(timeout=remaining)
                        continue
                    item, self._latest = self._latest, None
                    break
                else:
                    return
                if not self._running:
                    return
            if item is None:
                continue
            frame_started = time.monotonic()
            samples = item
            rates: dict[str, float] = {}
            for sample in samples:
                sensor_id = str(sample.sensor_id)
                meter = self._rates.setdefault(sensor_id, _FrameRate())
                rates[sensor_id] = meter.update(frame_started)
            with self._clients_lock:
                clients = tuple(self._clients.items())
            by_mode: dict[str, list[socket.socket]] = {}
            for client, mode in clients:
                by_mode.setdefault(mode, []).append(client)
            failed: list[socket.socket] = []
            for mode, mode_clients in by_mode.items():
                try:
                    frame = _encode_message(
                        {
                            "type": "tactile_frame",
                            "protocol": STREAM_PROTOCOL,
                            "time": time.time(),
                            "sensors": self._encode_samples(samples, rates, mode),
                        }
                    )
                except Exception:
                    continue
                for client in mode_clients:
                    try:
                        client.sendall(frame)
                    except OSError:
                        failed.append(client)
            if failed:
                with self._clients_lock:
                    for client in failed:
                        self._clients.pop(client, None)
                        client.close()
                self._notify_visual_modes()
            if next_frame <= 0:
                next_frame = frame_started + interval
            else:
                next_frame += interval
            if next_frame < time.monotonic():
                next_frame = time.monotonic()

    def close(self) -> None:
        if not self._running and self._listener is None:
            return
        self._running = False
        with self._condition:
            self._condition.notify_all()
        listener, self._listener = self._listener, None
        if listener is not None:
            listener.close()
        with self._clients_lock:
            clients, self._clients = tuple(self._clients), {}
        self._notify_visual_modes()
        for client in clients:
            client.close()
        for thread in (self._accept_thread, self._broadcast_thread):
            if thread is not None and thread.is_alive():
                thread.join(timeout=1.0)
        self._accept_thread = None
        self._broadcast_thread = None
        if self._owns_path:
            self.path.unlink(missing_ok=True)
            self._owns_path = False

    def __enter__(self) -> "TactileStreamPublisher":
        self.start()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()


class TactileStreamSubscriber:
    """Read visual payloads from the process that owns the Xense devices."""

    def __init__(
        self,
        path: str | Path | None = None,
        *,
        visual_mode: str = "rectify",
    ) -> None:
        if visual_mode not in STREAM_MODES:
            raise ValueError(f"unsupported visual mode: {visual_mode}")
        self.path = Path(path) if path is not None else default_tactile_stream_path()
        self.visual_mode = visual_mode
        self._connection: socket.socket | None = None

    @property
    def is_connected(self) -> bool:
        return self._connection is not None

    def connect(self, timeout_s: float = 1.0) -> None:
        self.close()
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        connection.settimeout(timeout_s)
        try:
            connection.connect(str(self.path))
            connection.sendall(
                _encode_message(
                    {
                        "type": "subscribe",
                        "protocol": STREAM_PROTOCOL,
                        "visual_mode": self.visual_mode,
                    }
                )
            )
            reply = _recv_message(connection)
            if reply.get("type") != "subscribed":
                raise ConnectionError("tactile stream did not accept subscription")
        except Exception:
            connection.close()
            raise
        self._connection = connection

    def read(self, timeout_s: float = 2.0) -> dict[str, Any]:
        message = json.loads(self.read_encoded(timeout_s).decode("utf-8"))
        if not isinstance(message, dict):
            raise ValueError("tactile stream frame must be an object")
        if message.get("type") not in ("frame", "tactile_frame"):
            raise ValueError("unexpected tactile stream message")
        if int(message.get("protocol", -1)) != STREAM_PROTOCOL:
            raise ValueError("unsupported tactile stream protocol")
        sensors = message.get("sensors")
        if not isinstance(sensors, list):
            raise ValueError("tactile stream frame has no sensor list")
        return message

    def read_encoded(self, timeout_s: float = 2.0) -> bytes:
        """Read one already-serialized frame for zero-copy backend relay."""
        if self._connection is None:
            raise RuntimeError("tactile stream is not connected")
        self._connection.settimeout(timeout_s)
        return _recv_payload(self._connection)

    def close(self) -> None:
        connection, self._connection = self._connection, None
        if connection is not None:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            connection.close()

    def __enter__(self) -> "TactileStreamSubscriber":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()
