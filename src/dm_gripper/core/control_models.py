"""Public models and validated configuration for tactile grasp control."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field, replace
from enum import Enum
from pathlib import Path
from typing import Any, Mapping


class TactileControlErrorCode(str, Enum):
    NOT_CONNECTED = "not_connected"
    ALREADY_ACTIVE = "already_active"
    INVALID_CONFIG = "invalid_config"
    UNCALIBRATED = "uncalibrated"
    INVALID_ARGUMENT = "invalid_argument"
    SENSOR_MISMATCH = "sensor_mismatch"
    SENSOR_TIMEOUT = "sensor_timeout"
    SENSOR_DESYNC = "sensor_desync"
    MOTOR_FAULT = "motor_fault"
    CONTROL_FAULT = "control_fault"
    TIMEOUT = "timeout"


class TactileControlError(RuntimeError):
    def __init__(self, code: TactileControlErrorCode, message: str) -> None:
        super().__init__(message)
        self.code = code


class TactileControlLifecycle(str, Enum):
    DISABLED = "disabled"
    ACTIVE = "active"
    RELEASING = "releasing"
    FAULT = "fault"


class DirectForcePhase(str, Enum):
    """Lifecycle label, not a contact-control state machine."""

    IDLE = "idle"
    CONTINUOUS = "continuous_admittance"
    STOPPED = "stopped"


class TactileFailurePolicy(str, Enum):
    HOLD = "hold"
    RELEASE = "release"


class AdmittanceProfile(str, Enum):
    """Named starting points for continuous tactile-force applications."""

    DEFAULT = "default"
    DELICATE = "delicate"
    TWEEZER = "tweezer"


@dataclass(frozen=True)
class AdmittanceConfig:
    """Public, hardware-independent parameters of the direct-force law.

    The parameters affect only the outer force-to-motion law. Motor gains and
    the motor torque ceiling deliberately remain in the validated device
    configuration.
    """

    mass: float = 0.05
    force_gain: float = 400.0
    free_damping: float = 1.0
    contact_damping: float = 10.0
    force_rate_damping: float = 0.25
    force_rate_filter_time: float = 0.04
    max_close_speed: float = 60.0
    max_open_speed: float = 30.0

    def __post_init__(self) -> None:
        values = asdict(self)
        if not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in values.values()
        ):
            raise ValueError("all admittance parameters must be finite numbers")
        if any(value <= 0 for value in values.values()):
            raise ValueError("all admittance parameters must be positive")
        if self.max_close_speed > 100.0:
            raise ValueError("max_close_speed must not exceed 100.0%/s")
        if self.max_open_speed > 60.0:
            raise ValueError("max_open_speed must not exceed 60.0%/s")

    @classmethod
    def from_profile(
        cls, profile: AdmittanceProfile | str
    ) -> "AdmittanceConfig":
        """Return a documented tuning starting point for one application."""

        try:
            selected = AdmittanceProfile(profile)
        except ValueError as exc:
            choices = ", ".join(item.value for item in AdmittanceProfile)
            raise ValueError(
                f"unknown admittance profile {profile!r}; choose one of: {choices}"
            ) from exc
        if selected is AdmittanceProfile.DELICATE:
            return cls(
                mass=0.06,
                force_gain=250.0,
                free_damping=1.5,
                contact_damping=14.0,
                force_rate_damping=0.35,
                force_rate_filter_time=0.05,
                max_close_speed=35.0,
                max_open_speed=20.0,
            )
        if selected is AdmittanceProfile.TWEEZER:
            return cls(
                mass=0.05,
                force_gain=320.0,
                free_damping=1.0,
                contact_damping=14.0,
                force_rate_damping=0.40,
                force_rate_filter_time=0.04,
                max_close_speed=50.0,
                max_open_speed=25.0,
            )
        return cls()


@dataclass(frozen=True)
class SlipControlConfig:
    """Public filtering and target-adaptation parameters for slip control."""

    target_multiplier: float = 2.0
    motion_gate: float = 1.0
    persistence: float = 0.25
    probability_threshold: float = 0.70

    def __post_init__(self) -> None:
        values = asdict(self)
        if not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in values.values()
        ):
            raise ValueError("all slip-control parameters must be finite numbers")
        if any(value <= 0 for value in values.values()):
            raise ValueError("all slip-control parameters must be positive")
        if self.target_multiplier < 1.0:
            raise ValueError("target_multiplier must be at least 1.0")
        if not 0.0 < self.probability_threshold < 1.0:
            raise ValueError("probability_threshold must be between 0 and 1")


@dataclass(frozen=True)
class SensorForceCalibration:
    """Mapping from one Xense raw resultant/depth output to control units."""

    serial_number: str
    validated: bool
    normal_axis: int
    force_bias_raw: tuple[float, float, float]
    force_scale_n_per_raw: tuple[float, float, float]
    normal_force_absolute: bool = False
    depth_zero_raw: float | None = None
    depth_sign: float = 1.0
    depth_scale_mm_per_raw: float = 1.0

    def __post_init__(self) -> None:
        if not self.serial_number:
            raise ValueError("calibration serial_number must not be empty")
        if self.normal_axis not in (0, 1, 2):
            raise ValueError("normal_axis must be 0, 1, or 2")
        if len(self.force_bias_raw) != 3 or len(self.force_scale_n_per_raw) != 3:
            raise ValueError("force bias and scale must each contain three values")
        if type(self.normal_force_absolute) is not bool:
            raise ValueError("normal_force_absolute must be a boolean")
        values = (*self.force_bias_raw, *self.force_scale_n_per_raw)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("force calibration values must be finite")
        if any(abs(value) <= 1e-12 for value in self.force_scale_n_per_raw):
            raise ValueError("force scale values must be non-zero")
        if self.depth_zero_raw is not None and not math.isfinite(self.depth_zero_raw):
            raise ValueError("depth_zero_raw must be finite")
        if not math.isfinite(self.depth_sign) or self.depth_sign == 0:
            raise ValueError("depth_sign must be finite and non-zero")
        if not math.isfinite(self.depth_scale_mm_per_raw) or self.depth_scale_mm_per_raw <= 0:
            raise ValueError("depth_scale_mm_per_raw must be positive")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any]) -> "SensorForceCalibration":
        serial_number = data.get("serial_number")
        validated = data.get("validated", False)
        normal_axis = data.get("normal_axis")
        if not isinstance(serial_number, str) or not serial_number:
            raise ValueError("calibration serial_number must be a non-empty string")
        if type(validated) is not bool:
            raise ValueError("calibration validated must be a JSON boolean")
        if type(normal_axis) is not int:
            raise ValueError("calibration normal_axis must be an integer")
        return cls(
            serial_number=serial_number,
            validated=validated,
            normal_axis=normal_axis,
            force_bias_raw=tuple(float(value) for value in data["force_bias_raw"]),
            force_scale_n_per_raw=tuple(
                float(value) for value in data["force_scale_n_per_raw"]
            ),
            normal_force_absolute=data.get("normal_force_absolute", False),
            depth_zero_raw=(
                None if data.get("depth_zero_raw") is None else float(data["depth_zero_raw"])
            ),
            depth_sign=float(data.get("depth_sign", 1.0)),
            depth_scale_mm_per_raw=float(data.get("depth_scale_mm_per_raw", 1.0)),
        )


@dataclass(frozen=True)
class TactileRuntimeConfig:
    """Perception, synchronization and actuator-safety parameters."""

    contact_force_start_n: float = 0.03
    contact_force_full_n: float = 0.15
    contact_depth_start_mm: float = 0.03
    contact_depth_full_mm: float = 0.15
    slip_ratio_start: float = 0.45
    slip_ratio_full: float = 0.75
    slip_marker_speed_start: float = 2.0
    slip_marker_speed_full: float = 10.0
    slip_entropy_rate_start: float = 0.5
    slip_entropy_rate_full: float = 2.0
    force_filter_time_constant_s: float = 0.035
    contact_filter_time_constant_s: float = 0.025
    verified_max_force_n: float = 4.0
    max_open_speed_pct_s: float = 60.0
    position_tolerance_pct: float = 0.4
    force_tolerance_n: float = 0.08
    force_stable_time_s: float = 0.20
    both_contact_confidence: float = 0.75
    max_reference_lead_pct: float = 2.0
    max_tactile_age_ms: float = 100.0
    max_pair_delta_ms: float = 35.0
    motor_reference_timeout_s: float = 0.12
    slip_force_increase_n_s: float = 0.8
    stable_force_decrease_n_s: float = 0.08
    release_force_ramp_n_s: float = 2.0
    release_contact_force_n: float = 0.08
    motor_kp: float = 1.0
    motor_kd: float = 1.2

    def __post_init__(self) -> None:
        positive = asdict(self)
        if not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in positive.values()
        ):
            raise ValueError("all tactile runtime parameters must be finite numbers")
        if any(value <= 0 for value in positive.values()):
            raise ValueError("tactile runtime parameters must be positive")
        if self.contact_force_full_n <= self.contact_force_start_n:
            raise ValueError("contact_force_full_n must exceed contact_force_start_n")
        if self.contact_depth_full_mm <= self.contact_depth_start_mm:
            raise ValueError("contact_depth_full_mm must exceed contact_depth_start_mm")
        if self.slip_ratio_full <= self.slip_ratio_start:
            raise ValueError("slip_ratio_full must exceed slip_ratio_start")
        if self.slip_marker_speed_full <= self.slip_marker_speed_start:
            raise ValueError(
                "slip_marker_speed_full must exceed slip_marker_speed_start"
            )
        if self.slip_entropy_rate_full <= self.slip_entropy_rate_start:
            raise ValueError(
                "slip_entropy_rate_full must exceed slip_entropy_rate_start"
            )
        if not 0 < self.both_contact_confidence <= 1:
            raise ValueError("both_contact_confidence must be in (0, 1]")
        if self.motor_kp > 5.0 or self.motor_kd > 5.0:
            raise ValueError("tactile motor kp and kd must not exceed 5.0")
        if self.max_open_speed_pct_s > 60.0:
            raise ValueError("max_open_speed_pct_s must not exceed 60.0")

    @classmethod
    def from_mapping(cls, data: Mapping[str, Any] | None) -> "TactileRuntimeConfig":
        if not data:
            return cls()
        known = set(cls.__dataclass_fields__)
        unknown = set(data) - known
        if unknown:
            raise ValueError(f"unknown runtime configuration keys: {sorted(unknown)}")
        return cls(**{key: float(value) for key, value in data.items()})


@dataclass(frozen=True)
class DirectForceControllerConfig:
    """Continuous variable-damping admittance parameters.

    These values shape one uninterrupted force-to-motion law. They are not
    contact-state gates and require no separate commissioning result to
    enable the loop.
    """

    admittance_mass: float = 0.05
    force_gain_pct_s2_per_n: float = 400.0
    free_damping_s_inv: float = 1.0
    contact_damping_s_inv: float = 10.0
    force_rate_damping_per_n: float = 0.25
    force_rate_filter_time_constant_s: float = 0.04
    max_close_speed_pct_s: float = 60.0
    max_open_speed_pct_s: float = 30.0
    motor_kp: float = 2.48
    motor_kd: float = 0.40
    motor_torque_limit_nm: float = 0.25
    slip_target_multiplier: float = 2.0
    slip_motion_gate_pct_s: float = 1.0
    slip_persistence_s: float = 0.25
    slip_probability_threshold: float = 0.70

    def __post_init__(self) -> None:
        numeric = asdict(self)
        if not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in numeric.values()
        ):
            raise ValueError("all direct-force parameters must be finite numbers")
        if any(value <= 0 for value in numeric.values()):
            raise ValueError("continuous admittance parameters must be positive")
        if self.motor_kp > 5.0 or self.motor_kd > 5.0:
            raise ValueError("direct-force motor kp and kd must not exceed 5.0")
        if self.max_close_speed_pct_s > 100.0:
            raise ValueError("max_close_speed_pct_s must not exceed 100.0")
        if self.max_open_speed_pct_s > 60.0:
            raise ValueError("max_open_speed_pct_s must not exceed 60.0")
        if self.slip_target_multiplier < 1.0:
            raise ValueError("slip_target_multiplier must be at least 1.0")
        if not 0.0 < self.slip_probability_threshold < 1.0:
            raise ValueError("slip_probability_threshold must be between 0 and 1")

    def admittance_config(self) -> AdmittanceConfig:
        """Return the public outer-loop subset of this device configuration."""

        return AdmittanceConfig(
            mass=self.admittance_mass,
            force_gain=self.force_gain_pct_s2_per_n,
            free_damping=self.free_damping_s_inv,
            contact_damping=self.contact_damping_s_inv,
            force_rate_damping=self.force_rate_damping_per_n,
            force_rate_filter_time=self.force_rate_filter_time_constant_s,
            max_close_speed=self.max_close_speed_pct_s,
            max_open_speed=self.max_open_speed_pct_s,
        )

    def with_admittance_config(
        self, config: AdmittanceConfig
    ) -> "DirectForceControllerConfig":
        """Return a copy with only public outer-loop parameters replaced."""

        if not isinstance(config, AdmittanceConfig):
            raise TypeError("config must be an AdmittanceConfig")
        return replace(
            self,
            admittance_mass=config.mass,
            force_gain_pct_s2_per_n=config.force_gain,
            free_damping_s_inv=config.free_damping,
            contact_damping_s_inv=config.contact_damping,
            force_rate_damping_per_n=config.force_rate_damping,
            force_rate_filter_time_constant_s=config.force_rate_filter_time,
            max_close_speed_pct_s=config.max_close_speed,
            max_open_speed_pct_s=config.max_open_speed,
        )

    def slip_control_config(self) -> SlipControlConfig:
        """Return the public slip filtering and target-adaptation subset."""

        return SlipControlConfig(
            target_multiplier=self.slip_target_multiplier,
            motion_gate=self.slip_motion_gate_pct_s,
            persistence=self.slip_persistence_s,
            probability_threshold=self.slip_probability_threshold,
        )

    def with_slip_control_config(
        self, config: SlipControlConfig
    ) -> "DirectForceControllerConfig":
        """Return a copy with only public slip-control parameters replaced."""

        if not isinstance(config, SlipControlConfig):
            raise TypeError("config must be a SlipControlConfig")
        return replace(
            self,
            slip_target_multiplier=config.target_multiplier,
            slip_motion_gate_pct_s=config.motion_gate,
            slip_persistence_s=config.persistence,
            slip_probability_threshold=config.probability_threshold,
        )

    @classmethod
    def from_mapping(
        cls, data: Mapping[str, Any] | None
    ) -> "DirectForceControllerConfig":
        if not data:
            return cls()
        known = set(cls.__dataclass_fields__)
        unknown = set(data) - known
        if unknown:
            raise ValueError(
                f"unknown direct_force configuration keys: {sorted(unknown)}"
            )
        return cls(**{key: float(value) for key, value in data.items()})


@dataclass(frozen=True)
class TactileSystemConfig:
    left: SensorForceCalibration
    right: SensorForceCalibration
    runtime: TactileRuntimeConfig = field(default_factory=TactileRuntimeConfig)
    direct_force: DirectForceControllerConfig = field(
        default_factory=DirectForceControllerConfig
    )
    schema_version: int = 1

    def __post_init__(self) -> None:
        if self.schema_version != 1:
            raise ValueError(f"unsupported tactile control schema {self.schema_version}")
        if self.left.serial_number == self.right.serial_number:
            raise ValueError("left and right sensor serial numbers must differ")

    def require_validated(self) -> None:
        invalid = [
            calibration.serial_number
            for calibration in (self.left, self.right)
            if not calibration.validated
        ]
        if invalid:
            raise TactileControlError(
                TactileControlErrorCode.UNCALIBRATED,
                "force calibration is not validated for sensor(s): " + ", ".join(invalid),
            )

    @classmethod
    def load(cls, path: str | Path) -> "TactileSystemConfig":
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8"))
            return cls(
                left=SensorForceCalibration.from_mapping(data["left"]),
                right=SensorForceCalibration.from_mapping(data["right"]),
                runtime=TactileRuntimeConfig.from_mapping(data["runtime"]),
                direct_force=DirectForceControllerConfig.from_mapping(
                    data.get("direct_force")
                ),
                schema_version=int(data.get("schema_version", 0)),
            )
        except TactileControlError:
            raise
        except Exception as exc:
            raise TactileControlError(
                TactileControlErrorCode.INVALID_CONFIG,
                f"failed to load tactile control configuration {path}: {exc}",
            ) from exc


@dataclass(frozen=True)
class TactileObservation:
    sensor_id: str
    frame_seq: int
    host_timestamp_ns: int
    sensor_timestamp_s: float | None
    normal_force_n: float
    shear_force_n: float
    penetration_mm: float | None
    contact_confidence: float
    slip_probability: float
    instant_normal_force_n: float | None = None
    contact_area_ratio: float | None = None
    marker_speed: float | None = None
    marker_entropy_rate: float | None = None


@dataclass(frozen=True)
class DirectForceGraspCommand:
    """Unknown-width continuous tactile force-regulation request."""

    target_force_n: float
    timeout_s: float
    adaptive_slip: bool = False
    tactile_failure_policy: TactileFailurePolicy | str = TactileFailurePolicy.RELEASE

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(value)
            for value in (self.target_force_n, self.timeout_s)
        ):
            raise ValueError("direct-force grasp parameters must be finite")
        if self.target_force_n <= 0:
            raise ValueError("target_force_n must be positive")
        if self.timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        try:
            failure_policy = TactileFailurePolicy(self.tactile_failure_policy)
        except ValueError as exc:
            raise ValueError(
                "tactile_failure_policy must be 'hold' or 'release'"
            ) from exc
        object.__setattr__(self, "tactile_failure_policy", failure_policy)


@dataclass(frozen=True)
class DirectForceControlOutput:
    phase: DirectForcePhase
    reference_opening_pct: float
    close_speed_pct_s: float
    control_force_n: float
    adaptive_force_n: float
    slip_probability: float
    constraint_active: bool
    force_reached: bool
    contact_cycle: int
    motor_torque_limit_nm: float


@dataclass(frozen=True)
class ForceGraspResult:
    success: bool
    reason: str
    elapsed_s: float
    requested_force_n: float
    actual_force_n: float
    left_force_n: float
    right_force_n: float
    actual_opening_pct: float
    contact_cycle: int


@dataclass(frozen=True)
class TactileControlState:
    connected: bool = False
    lifecycle: TactileControlLifecycle = TactileControlLifecycle.DISABLED
    active: bool = False
    target_force_n: float | None = None
    adaptive_force_n: float | None = None
    actual_opening_pct: float | None = None
    actual_opening_mm: float | None = None
    close_speed_pct_s: float = 0.0
    control_force_n: float = 0.0
    left_force_n: float = 0.0
    right_force_n: float = 0.0
    left_contact_confidence: float = 0.0
    right_contact_confidence: float = 0.0
    left_contact: bool = False
    right_contact: bool = False
    force_error_n: float | None = None
    slip_probability: float = 0.0
    tactile_age_ms: float | None = None
    pair_delta_ms: float | None = None
    constraint_active: bool = False
    force_reached: bool = False
    direct_force_phase: DirectForcePhase = DirectForcePhase.IDLE
    torque_command_nm: float = 0.0
    motor_torque_limit_nm: float = 0.0
    actual_motor_torque_nm: float = 0.0
    contact_cycle: int = 0
    control_kind: str = "none"
    active_limit: str | None = None
    terminal_reason: str | None = None
    fault: str | None = None
