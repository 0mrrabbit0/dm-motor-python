"""Stable exceptions and error codes for tactile devices."""

from __future__ import annotations

from enum import Enum


class TactileErrorCode(str, Enum):
    SDK_UNAVAILABLE = "sdk_unavailable"
    ENUMERATION_FAILED = "enumeration_failed"
    DEVICE_NOT_FOUND = "device_not_found"
    DEVICE_OPEN_FAILED = "device_open_failed"
    DEVICE_NOT_OPEN = "device_not_open"
    DEVICE_ALREADY_OPEN = "device_already_open"
    READ_FAILED = "read_failed"
    INVALID_FRAME = "invalid_frame"
    CALIBRATION_FAILED = "calibration_failed"
    RECORDING_FAILED = "recording_failed"
    REPLAY_EXHAUSTED = "replay_exhausted"


class TactileError(RuntimeError):
    """Base error with a stable machine-readable code."""

    def __init__(self, code: TactileErrorCode, message: str) -> None:
        super().__init__(message)
        self.code = code


class TactileSdkUnavailableError(TactileError):
    def __init__(self, message: str = "XenseSDK is not installed or cannot be imported") -> None:
        super().__init__(TactileErrorCode.SDK_UNAVAILABLE, message)


class TactileDeviceError(TactileError):
    pass


class TactileFrameError(TactileError):
    pass


class TactileRecordingError(TactileError):
    pass
