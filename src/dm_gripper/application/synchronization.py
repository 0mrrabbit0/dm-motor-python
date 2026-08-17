"""Bounded nearest-neighbour synchronization for two tactile streams."""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable

from dm_gripper.core.control_models import (
    TactileControlError,
    TactileControlErrorCode,
)
from dm_gripper.core.tactile_models import TactilePair, TactileSample
from dm_gripper.hal.interfaces.tactile_sensor import TactileSensorPort


class SynchronizedTactileReader:
    """Read two sensors concurrently and return the closest timestamp pair.

    The buffers are deliberately bounded. Old unmatched frames are discarded,
    so a stalled stream cannot cause unbounded memory growth or delayed control.
    Sources must already be open before :meth:`start` is called.
    """

    def __init__(
        self,
        left: TactileSensorPort,
        right: TactileSensorPort,
        *,
        max_pair_delta_ms: float,
        buffer_size: int = 8,
        monotonic: Callable[[], float] = time.monotonic,
    ) -> None:
        if left.sensor_id == right.sensor_id:
            raise ValueError("left and right sensor serial numbers must differ")
        if max_pair_delta_ms <= 0:
            raise ValueError("max_pair_delta_ms must be positive")
        if buffer_size < 2:
            raise ValueError("buffer_size must be at least 2")
        self.left = left
        self.right = right
        self.max_pair_delta_ms = float(max_pair_delta_ms)
        self._monotonic = monotonic
        self._left_buffer: deque[TactileSample] = deque(maxlen=buffer_size)
        self._right_buffer: deque[TactileSample] = deque(maxlen=buffer_size)
        self._condition = threading.Condition()
        self._running = False
        self._threads: list[threading.Thread] = []
        self._fault: Exception | None = None

    def start(self) -> None:
        with self._condition:
            if self._running:
                raise RuntimeError("synchronized tactile reader is already running")
            if not self.left.is_open or not self.right.is_open:
                raise RuntimeError("both tactile sources must be open")
            self._left_buffer.clear()
            self._right_buffer.clear()
            self._fault = None
            self._running = True
            self._threads = [
                threading.Thread(
                    target=self._read_loop,
                    args=(self.left, self._left_buffer),
                    name="tactile-left-reader",
                    daemon=True,
                ),
                threading.Thread(
                    target=self._read_loop,
                    args=(self.right, self._right_buffer),
                    name="tactile-right-reader",
                    daemon=True,
                ),
            ]
            for thread in self._threads:
                thread.start()

    @staticmethod
    def _sample_time_s(sample: TactileSample) -> float:
        # Each Xense device can own an independent sensor clock. Inter-device
        # pairing therefore uses the common host monotonic clock captured at
        # the SDK read boundary; sensor timestamps remain available per frame.
        return sample.host_timestamp_ns / 1_000_000_000.0

    @classmethod
    def _delta_ms(cls, left: TactileSample, right: TactileSample) -> float:
        return abs(cls._sample_time_s(left) - cls._sample_time_s(right)) * 1000.0

    def _read_loop(
        self,
        source: TactileSensorPort,
        buffer: deque[TactileSample],
    ) -> None:
        while True:
            with self._condition:
                if not self._running:
                    return
            try:
                sample = source.read()
            except Exception as exc:
                with self._condition:
                    if self._running:
                        self._fault = exc
                        self._running = False
                    self._condition.notify_all()
                return
            with self._condition:
                if not self._running:
                    return
                buffer.append(sample)
                self._condition.notify_all()

    def _take_best_pair(self) -> TactilePair | None:
        if not self._left_buffer or not self._right_buffer:
            return None
        best: tuple[float, int, int] | None = None
        for left_index, left in enumerate(self._left_buffer):
            for right_index, right in enumerate(self._right_buffer):
                candidate = (self._delta_ms(left, right), left_index, right_index)
                if best is None or candidate < best:
                    best = candidate
        assert best is not None
        delta_ms, left_index, right_index = best
        if delta_ms > self.max_pair_delta_ms:
            left_time = self._sample_time_s(self._left_buffer[0])
            right_time = self._sample_time_s(self._right_buffer[0])
            if left_time <= right_time:
                self._left_buffer.popleft()
            else:
                self._right_buffer.popleft()
            return None

        left = self._left_buffer[left_index]
        right = self._right_buffer[right_index]
        for _ in range(left_index + 1):
            self._left_buffer.popleft()
        for _ in range(right_index + 1):
            self._right_buffer.popleft()
        return TactilePair(left=left, right=right)

    def read_pair(self, timeout_s: float) -> TactilePair:
        if timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        deadline = self._monotonic() + timeout_s
        with self._condition:
            while True:
                if self._fault is not None:
                    raise self._fault
                pair = self._take_best_pair()
                if pair is not None:
                    return pair
                if not self._running:
                    raise TactileControlError(
                        TactileControlErrorCode.SENSOR_TIMEOUT,
                        "synchronized tactile reader stopped",
                    )
                remaining = deadline - self._monotonic()
                if remaining <= 0:
                    left_health = self.left.health()
                    right_health = self.right.health()
                    closest_delta_ms = None
                    if self._left_buffer and self._right_buffer:
                        closest_delta_ms = min(
                            self._delta_ms(left, right)
                            for left in self._left_buffer
                            for right in self._right_buffer
                        )

                    def describe(health, buffered: int) -> str:
                        age = (
                            "n/a"
                            if health.data_age_ms is None
                            else f"{health.data_age_ms:.1f}ms"
                        )
                        return (
                            f"{health.sensor_id}:frames={health.frames_read},"
                            f"age={age},buffer={buffered},state={health.state.value}"
                        )

                    delta = (
                        "n/a"
                        if closest_delta_ms is None
                        else f"{closest_delta_ms:.1f}ms"
                    )
                    raise TactileControlError(
                        TactileControlErrorCode.SENSOR_TIMEOUT,
                        "timed out waiting for a synchronized tactile pair; "
                        f"{describe(left_health, len(self._left_buffer))}; "
                        f"{describe(right_health, len(self._right_buffer))}; "
                        f"closest_delta={delta}, "
                        f"allowed_delta={self.max_pair_delta_ms:.1f}ms",
                    )
                self._condition.wait(remaining)

    def stop(self) -> None:
        with self._condition:
            self._running = False
            self._condition.notify_all()
        for thread in self._threads:
            if thread.is_alive() and thread is not threading.current_thread():
                thread.join(timeout=0.5)
        self._threads.clear()
