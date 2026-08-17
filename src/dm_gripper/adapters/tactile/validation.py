"""Validation of Xense output values at the SDK boundary."""

from __future__ import annotations

import math

import numpy as np

from dm_gripper.domain.errors import TactileErrorCode, TactileFrameError
from dm_gripper.domain.tactile_models import TactileOutput, TactileValue


def _invalid(output: TactileOutput, reason: str) -> TactileFrameError:
    return TactileFrameError(
        TactileErrorCode.INVALID_FRAME,
        f"invalid {output.value} from XenseSDK: {reason}",
    )


def validate_output(output: TactileOutput, value: object) -> TactileValue:
    if value is None:
        raise _invalid(output, "value is None")

    if output is TactileOutput.TIMESTAMP:
        try:
            timestamp = float(value)
        except (TypeError, ValueError) as exc:
            raise _invalid(output, "expected a numeric timestamp") from exc
        if not math.isfinite(timestamp):
            raise _invalid(output, "timestamp is not finite")
        return timestamp

    if not isinstance(value, np.ndarray):
        raise _invalid(output, f"expected numpy.ndarray, got {type(value).__name__}")
    if value.size == 0:
        raise _invalid(output, "array is empty")
    if value.dtype == object:
        raise _invalid(output, "object arrays are not supported")
    if np.issubdtype(value.dtype, np.number) and not np.isfinite(value).all():
        raise _invalid(output, "array contains NaN or Inf")

    if output in {TactileOutput.RAW, TactileOutput.RECTIFY, TactileOutput.DIFFERENCE}:
        if value.ndim != 3 or value.shape[-1] not in (1, 3, 4):
            raise _invalid(output, f"expected HxWxC image, got shape {value.shape}")
    elif output is TactileOutput.DEPTH:
        if value.ndim != 2:
            raise _invalid(output, f"expected 2-D depth map, got shape {value.shape}")
    elif output is TactileOutput.MARKER_2D:
        if value.ndim != 3 or value.shape[-1] != 2:
            raise _invalid(output, f"expected (..., 2), got shape {value.shape}")
    elif output in {
        TactileOutput.FORCE,
        TactileOutput.FORCE_NORM,
        TactileOutput.MESH_3D,
        TactileOutput.MESH_3D_INIT,
        TactileOutput.MESH_3D_FLOW,
    }:
        if value.ndim != 3 or value.shape[-1] != 3:
            raise _invalid(output, f"expected (..., 3), got shape {value.shape}")
    elif output is TactileOutput.FORCE_RESULTANT:
        if value.shape != (6,):
            raise _invalid(output, f"expected shape (6,), got {value.shape}")

    return value
