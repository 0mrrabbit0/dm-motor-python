"""Encode tactile samples for the local read-only observation stream."""

from __future__ import annotations

import base64
from typing import Any

import cv2
import numpy as np

from dm_gripper.domain.tactile_models import TactileOutput, TactileSample
from .visualization import _as_bgr, _depth_image, _force_image, _vector_image


VISUAL_MODES = ("rectify", "depth", "force", "vectors")


def _encode_image(image: np.ndarray | None, *, quality: int = 82) -> str | None:
    bgr = _as_bgr(image)
    if bgr is None:
        return None
    height, width = bgr.shape[:2]
    if width > 960:
        scale = 960.0 / width
        bgr = cv2.resize(
            bgr,
            (960, max(1, int(height * scale))),
            interpolation=cv2.INTER_AREA,
        )
    ok, encoded = cv2.imencode(
        ".jpg",
        bgr,
        [cv2.IMWRITE_JPEG_QUALITY, int(quality)],
    )
    if not ok:
        return None
    return "data:image/jpeg;base64," + base64.b64encode(encoded).decode("ascii")


def sample_payload(
    sample: TactileSample,
    fps: float,
    visual_mode: str = "all",
    *,
    image_quality: int = 82,
) -> dict[str, Any]:
    """Convert one tactile sample into the stable observation event schema."""
    if visual_mode not in (*VISUAL_MODES, "all", "none"):
        raise ValueError(f"unsupported visual mode: {visual_mode}")
    resultant = sample.force_resultant
    force_values = None
    if isinstance(resultant, np.ndarray) and resultant.size >= 6:
        force_values = [
            float(value) for value in np.asarray(resultant).reshape(-1)[:6]
        ]
    images: dict[str, str | None] = dict.fromkeys(VISUAL_MODES)
    requested_modes = VISUAL_MODES if visual_mode == "all" else (visual_mode,)
    for mode in requested_modes:
        if mode == "rectify":
            images[mode] = _encode_image(sample.rectify, quality=image_quality)
        elif mode == "depth":
            images[mode] = _encode_image(_depth_image(sample), quality=image_quality)
        elif mode == "force":
            images[mode] = _encode_image(_force_image(sample), quality=image_quality)
        elif mode == "vectors":
            images[mode] = _encode_image(_vector_image(sample), quality=image_quality)
    return {
        "sensor_id": sample.sensor_id,
        "frame_seq": sample.frame_seq,
        "age_ms": sample.age_ms,
        "fps": fps,
        "backend": sample.inference_backend.value,
        "inference_error": sample.inference_error,
        "outputs": sorted(output.value for output in sample.valid_outputs),
        "force_resultant": force_values,
        "image_mode": visual_mode,
        "images": images,
    }
