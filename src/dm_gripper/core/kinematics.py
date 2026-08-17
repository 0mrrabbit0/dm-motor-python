"""Hardware-independent kinematics for supported parallel-gripper mechanisms."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum


class MechanismType(str, Enum):
    """Mechanical transmissions supported by the built-in gripper controller."""

    RACK_AND_PINION = "rack_and_pinion"
    LEAD_SCREW = "lead_screw"


@dataclass(frozen=True)
class GripperCalibration:
    """Measured motor endpoints and optional physical jaw stroke."""

    mechanism: MechanismType
    angle_close: float
    angle_open: float
    stroke_mm: float | None = None

    def __post_init__(self) -> None:
        if not all(math.isfinite(value) for value in (self.angle_close, self.angle_open)):
            raise ValueError("calibration angles must be finite")
        if math.isclose(self.angle_close, self.angle_open, abs_tol=1e-12):
            raise ValueError("calibrated travel must be non-zero")
        if self.stroke_mm is not None and (
            not math.isfinite(self.stroke_mm) or self.stroke_mm <= 0
        ):
            raise ValueError("stroke_mm must be positive and finite")


class CalibratedLinearKinematics:
    """Endpoint-calibrated transmission shared by linear parallel jaws.

    Rack-and-pinion and lead-screw grippers have different force/friction
    behaviour, but both mechanisms in this product family have a linear motor
    coordinate over the calibrated jaw stroke.  Keeping the conversion here
    prevents motor drivers and control laws from depending on either layout.
    """

    mechanism: MechanismType

    def __init__(self, calibration: GripperCalibration) -> None:
        if calibration.mechanism is not self.mechanism:
            raise ValueError(
                f"{calibration.mechanism.value} calibration cannot be used with "
                f"{self.mechanism.value} kinematics"
            )
        self.calibration = calibration

    @property
    def angle_close(self) -> float:
        return self.calibration.angle_close

    @property
    def angle_open(self) -> float:
        return self.calibration.angle_open

    @property
    def stroke_mm(self) -> float | None:
        return self.calibration.stroke_mm

    @property
    def travel_rad(self) -> float:
        return self.angle_open - self.angle_close

    @property
    def open_direction(self) -> float:
        return 1.0 if self.travel_rad > 0 else -1.0

    def percent_to_motor_angle(self, opening_pct: float) -> float:
        return self.angle_close + self.travel_rad * opening_pct / 100.0

    def motor_angle_to_percent(self, angle_rad: float) -> float:
        return (angle_rad - self.angle_close) / self.travel_rad * 100.0

    def millimeters_to_motor_angle(self, opening_mm: float) -> float:
        if self.stroke_mm is None:
            raise RuntimeError("calibration with stroke_mm is required")
        return self.angle_close + self.travel_rad * opening_mm / self.stroke_mm

    def motor_angle_to_millimeters(self, angle_rad: float) -> float | None:
        if self.stroke_mm is None:
            return None
        return (angle_rad - self.angle_close) / self.travel_rad * self.stroke_mm

    def closing_torque_to_motor_torque(self, closing_torque_nm: float) -> float:
        """Convert the public closing-positive convention to motor sign."""

        return -self.open_direction * closing_torque_nm

    def motor_torque_to_closing_torque(self, motor_torque_nm: float) -> float:
        return -self.open_direction * motor_torque_nm

    def closing_speed_to_motor_velocity(self, closing_speed_pct_s: float) -> float:
        return -closing_speed_pct_s * self.travel_rad / 100.0

    def safe_open_angle(self, margin_rad: float) -> float:
        margin = min(abs(margin_rad), abs(self.travel_rad) * 0.05)
        return self.angle_open - math.copysign(margin, self.travel_rad)

    def clamp_motor_angle(self, angle_rad: float, *, open_margin_rad: float) -> float:
        safe_open = self.safe_open_angle(open_margin_rad)
        lower = min(self.angle_close, safe_open)
        upper = max(self.angle_close, safe_open)
        return max(lower, min(upper, angle_rad))


class RackAndPinionKinematics(CalibratedLinearKinematics):
    """Kinematics for a central pinion driving two opposed racks."""

    mechanism = MechanismType.RACK_AND_PINION


class LeadScrewKinematics(CalibratedLinearKinematics):
    """Kinematics for a motor-driven lead-screw parallel gripper."""

    mechanism = MechanismType.LEAD_SCREW


def create_kinematics(calibration: GripperCalibration) -> CalibratedLinearKinematics:
    """Build the mechanism strategy selected by a device calibration."""

    implementations = {
        MechanismType.RACK_AND_PINION: RackAndPinionKinematics,
        MechanismType.LEAD_SCREW: LeadScrewKinematics,
    }
    return implementations[calibration.mechanism](calibration)


__all__ = [
    "CalibratedLinearKinematics",
    "GripperCalibration",
    "LeadScrewKinematics",
    "MechanismType",
    "RackAndPinionKinematics",
    "create_kinematics",
]
