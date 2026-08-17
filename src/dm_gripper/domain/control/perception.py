"""Calibrated low-dimensional observations for tactile grasp control."""

from __future__ import annotations

import math

import numpy as np

from ..control_models import (
    SensorForceCalibration,
    TactileControllerConfig,
    TactileControlError,
    TactileControlErrorCode,
    TactileObservation,
)
from ..tactile_models import TactileOutput, TactileSample


def smoothstep01(value: float) -> float:
    value = max(0.0, min(1.0, float(value)))
    return value * value * (3.0 - 2.0 * value)


class TactileObservationFilter:
    def __init__(
        self,
        calibration: SensorForceCalibration,
        config: TactileControllerConfig,
    ) -> None:
        if not calibration.validated:
            raise TactileControlError(
                TactileControlErrorCode.UNCALIBRATED,
                f"force calibration for {calibration.serial_number} is not validated",
            )
        self.calibration = calibration
        self.config = config
        self._last_timestamp_s: float | None = None
        self._normal_filtered = 0.0
        self._shear_filtered = 0.0
        self._contact_filtered = 0.0
        self._previous_markers: np.ndarray | None = None
        self._marker_reference: np.ndarray | None = None
        self._previous_marker_entropy: float | None = None

    @staticmethod
    def _alpha(dt_s: float, time_constant_s: float) -> float:
        return 1.0 - math.exp(-max(0.0, dt_s) / time_constant_s)

    def update(self, sample: TactileSample) -> TactileObservation:
        if sample.sensor_id != self.calibration.serial_number:
            raise TactileControlError(
                TactileControlErrorCode.SENSOR_MISMATCH,
                f"sample is from {sample.sensor_id}, expected {self.calibration.serial_number}",
            )
        resultant = sample.force_resultant
        if resultant is None or resultant.size < 3:
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                f"ForceResultant is missing for sensor {sample.sensor_id}",
            )
        raw = np.asarray(resultant, dtype=np.float64).reshape(-1)[:3]
        calibrated = (raw - np.asarray(self.calibration.force_bias_raw)) * np.asarray(
            self.calibration.force_scale_n_per_raw
        )
        if not np.isfinite(calibrated).all():
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                f"calibrated force is invalid for sensor {sample.sensor_id}",
            )
        normal_component = float(calibrated[self.calibration.normal_axis])
        normal = (
            abs(normal_component)
            if self.calibration.normal_force_absolute
            else max(0.0, normal_component)
        )
        tangent_axes = [axis for axis in range(3) if axis != self.calibration.normal_axis]
        shear = float(np.linalg.norm(calibrated[tangent_axes]))

        timestamp_s = (
            sample.sensor_timestamp_s
            if sample.sensor_timestamp_s is not None
            else sample.host_timestamp_ns / 1_000_000_000.0
        )
        dt_s = 1.0 / 60.0 if self._last_timestamp_s is None else timestamp_s - self._last_timestamp_s
        if dt_s <= 0:
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                f"non-increasing tactile timestamp from {sample.sensor_id}",
            )
        self._last_timestamp_s = timestamp_s

        force_alpha = self._alpha(dt_s, self.config.force_filter_time_constant_s)
        self._normal_filtered += force_alpha * (normal - self._normal_filtered)
        self._shear_filtered += force_alpha * (shear - self._shear_filtered)

        force_contact = smoothstep01(
            (self._normal_filtered - self.config.contact_force_start_n)
            / (self.config.contact_force_full_n - self.config.contact_force_start_n)
        )
        penetration = None
        contact_area_ratio = None
        if sample.depth is not None and self.calibration.depth_zero_raw is not None:
            depth_array = np.asarray(sample.depth, dtype=np.float64)
            percentile = 98 if self.calibration.depth_sign > 0 else 2
            depth_raw = float(np.percentile(depth_array, percentile))
            penetration_map = self.calibration.depth_sign * (
                depth_array - self.calibration.depth_zero_raw
            ) * self.calibration.depth_scale_mm_per_raw
            penetration = max(
                0.0,
                self.calibration.depth_sign * (depth_raw - self.calibration.depth_zero_raw)
                * self.calibration.depth_scale_mm_per_raw,
            )
            contact_area_ratio = float(
                np.mean(penetration_map >= self.config.contact_depth_start_mm)
            )

        depth_contact = 0.0
        if penetration is not None:
            depth_contact = smoothstep01(
                (penetration - self.config.contact_depth_start_mm)
                / (
                    self.config.contact_depth_full_mm
                    - self.config.contact_depth_start_mm
                )
            )
        # Probabilistic OR: either calibrated force or calibrated deformation
        # can establish contact, while both channels reinforce confidence.
        contact_raw = 1.0 - (1.0 - force_contact) * (1.0 - depth_contact)
        contact_alpha = self._alpha(dt_s, self.config.contact_filter_time_constant_s)
        self._contact_filtered += contact_alpha * (contact_raw - self._contact_filtered)

        ratio = self._shear_filtered / max(
            self._normal_filtered,
            self.config.contact_force_start_n,
        )
        ratio_slip = smoothstep01(
            (ratio - self.config.slip_ratio_start)
            / (self.config.slip_ratio_full - self.config.slip_ratio_start)
        )
        marker_speed = None
        marker_entropy_rate = None
        marker_slip = 0.0
        markers = sample.get(TactileOutput.MARKER_2D)
        if isinstance(markers, np.ndarray) and markers.shape[-1:] == (2,):
            marker_array = np.asarray(markers, dtype=np.float64)
            if self._marker_reference is None or self._marker_reference.shape != marker_array.shape:
                self._marker_reference = marker_array.copy()
                self._previous_markers = marker_array.copy()
                self._previous_marker_entropy = 0.0
            else:
                assert self._previous_markers is not None
                marker_speed = float(
                    np.mean(
                        np.linalg.norm(marker_array - self._previous_markers, axis=-1)
                    )
                    / dt_s
                )
                displacement = np.linalg.norm(
                    marker_array - self._marker_reference, axis=-1
                ).reshape(-1)
                if displacement.size and float(np.max(displacement)) > 1e-12:
                    histogram, _ = np.histogram(displacement, bins=15)
                    probabilities = histogram[histogram > 0].astype(np.float64)
                    probabilities /= float(np.sum(probabilities))
                    entropy = float(
                        -np.sum(probabilities * np.log(probabilities)) / np.log(15.0)
                    )
                else:
                    entropy = 0.0
                previous_entropy = self._previous_marker_entropy or 0.0
                marker_entropy_rate = max(0.0, (entropy - previous_entropy) / dt_s)
                self._previous_markers = marker_array.copy()
                self._previous_marker_entropy = entropy
                speed_score = smoothstep01(
                    (marker_speed - self.config.slip_marker_speed_start)
                    / (
                        self.config.slip_marker_speed_full
                        - self.config.slip_marker_speed_start
                    )
                )
                entropy_score = smoothstep01(
                    (marker_entropy_rate - self.config.slip_entropy_rate_start)
                    / (
                        self.config.slip_entropy_rate_full
                        - self.config.slip_entropy_rate_start
                    )
                )
                marker_slip = min(speed_score, entropy_score)

        slip = self._contact_filtered * max(ratio_slip, marker_slip)

        return TactileObservation(
            sensor_id=sample.sensor_id,
            frame_seq=sample.frame_seq,
            host_timestamp_ns=sample.host_timestamp_ns,
            sensor_timestamp_s=sample.sensor_timestamp_s,
            normal_force_n=self._normal_filtered,
            shear_force_n=self._shear_filtered,
            penetration_mm=penetration,
            contact_confidence=max(0.0, min(1.0, self._contact_filtered)),
            slip_probability=max(0.0, min(1.0, slip)),
            instant_normal_force_n=normal,
            contact_area_ratio=contact_area_ratio,
            marker_speed=marker_speed,
            marker_entropy_rate=marker_entropy_rate,
        )
