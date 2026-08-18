"""Registry and factories for concrete motor and tactile drivers."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, Protocol

from dm_gripper.core.kinematics import MechanismType
from dm_gripper.hal.interfaces.gripper_actuator import GripperActuatorPort
from dm_gripper.hal.interfaces.tactile_sensor import TactileSensorPort

if TYPE_CHECKING:
    from dm_gripper.core.tactile_models import TactileOutput
else:
    TactileOutput = Any


@dataclass(frozen=True)
class MotorDriverRequest:
    can_id: int
    master_id: int
    adapter_serial: str | None
    calibration_path: str
    mechanism: MechanismType
    friction_path: str | None
    auto_enable: bool
    options: Mapping[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class TactileDriverRequest:
    left_id: str
    right_id: str
    outputs: tuple[TactileOutput, ...]
    options: Mapping[str, object] = field(default_factory=dict)


class MotorDriverFactory(Protocol):
    def __call__(self, request: MotorDriverRequest) -> "MotorSession": ...


class TactileDriverFactory(Protocol):
    def __call__(
        self,
        request: TactileDriverRequest,
    ) -> tuple[TactileSensorPort, TactileSensorPort]: ...


class MotorSession:
    """Own one vendor-neutral actuator and its transport lifecycle."""

    def __init__(
        self,
        actuator: GripperActuatorPort,
        close_transport: Callable[[], None],
    ) -> None:
        self.actuator = actuator
        self._close_transport = close_transport
        self._closed = False

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self.actuator.disable()
        except Exception:
            pass
        finally:
            self._close_transport()


_MOTOR_DRIVERS: dict[str, MotorDriverFactory] = {}
_TACTILE_DRIVERS: dict[str, TactileDriverFactory] = {}


def _driver_name(name: str) -> str:
    if not isinstance(name, str) or not name.strip():
        raise ValueError("hardware driver name must be a non-empty string")
    return name.strip().lower()


def register_motor_driver(
    name: str,
    factory: MotorDriverFactory,
    *,
    replace: bool = False,
) -> None:
    """Register a motor driver without changing application-layer code."""

    key = _driver_name(name)
    if key in _MOTOR_DRIVERS and not replace:
        raise ValueError(f"motor driver {key!r} is already registered")
    _MOTOR_DRIVERS[key] = factory


def register_tactile_driver(
    name: str,
    factory: TactileDriverFactory,
    *,
    replace: bool = False,
) -> None:
    """Register a tactile driver without changing application-layer code."""

    key = _driver_name(name)
    if key in _TACTILE_DRIVERS and not replace:
        raise ValueError(f"tactile driver {key!r} is already registered")
    _TACTILE_DRIVERS[key] = factory


def motor_driver_factory(name: str) -> MotorDriverFactory:
    key = _driver_name(name)
    try:
        return _MOTOR_DRIVERS[key]
    except KeyError as exc:
        available = ", ".join(sorted(_MOTOR_DRIVERS)) or "none"
        raise ValueError(
            f"unsupported motor driver {key!r}; registered drivers: {available}"
        ) from exc


def tactile_driver_factory(name: str) -> TactileDriverFactory:
    key = _driver_name(name)
    try:
        return _TACTILE_DRIVERS[key]
    except KeyError as exc:
        available = ", ".join(sorted(_TACTILE_DRIVERS)) or "none"
        raise ValueError(
            f"unsupported tactile driver {key!r}; registered drivers: {available}"
        ) from exc


def _open_damiao(request: MotorDriverRequest) -> MotorSession:
    from dm_gripper.hal.motor.damiao.controller import GripperController
    from dm_gripper.hal.motor.damiao.device import DmDevice

    options = dict(request.options)
    allowed = {
        "adapter_type",
        "dat_baud_hz",
        "motor_type",
        "nom_baud_hz",
        "serial_baud_hz",
        "serial_port",
    }
    unknown = sorted(set(options) - allowed)
    if unknown:
        raise ValueError(f"unsupported DaMiao motor option(s): {', '.join(unknown)}")

    motor_type = options.pop("motor_type", None)
    device = DmDevice() if motor_type is None else DmDevice(motor_type=motor_type)
    open_kwargs: dict[str, Any] = {
        "nom_baud_hz": options.pop("nom_baud_hz", 1_000_000),
        "adapter_type": options.pop("adapter_type", "auto"),
    }
    for option in ("dat_baud_hz", "serial_baud_hz", "serial_port"):
        if option in options:
            open_kwargs[option] = options.pop(option)
    if request.adapter_serial:
        open_kwargs["sn"] = request.adapter_serial

    try:
        device.open(**open_kwargs)
        controller = GripperController(
            device,
            request.can_id,
            request.master_id,
            mechanism=request.mechanism,
        )
        controller.load_calibration(request.calibration_path)
        if request.friction_path is not None:
            friction = Path(request.friction_path).expanduser().resolve()
            if not friction.is_file():
                raise FileNotFoundError(f"No friction model at {friction}")
            controller.load_friction(str(friction))
        if request.auto_enable:
            controller.enable()
    except Exception:
        device.close()
        raise
    return MotorSession(controller, device.close)


def _create_xense_pair(
    request: TactileDriverRequest,
) -> tuple[TactileSensorPort, TactileSensorPort]:
    from dm_gripper.hal.tactile.xense.sensor import XenseSensor

    options = dict(request.options)
    reserved = sorted(set(options).intersection({"outputs", "disable_infer"}))
    if reserved:
        raise ValueError(
            "Xense force-control runtime owns option(s): " + ", ".join(reserved)
        )
    left = XenseSensor(
        request.left_id,
        outputs=request.outputs,
        disable_infer=False,
        **options,
    )
    right = XenseSensor(
        request.right_id,
        outputs=request.outputs,
        disable_infer=False,
        **options,
    )
    return left, right


register_motor_driver("damiao", _open_damiao)
register_tactile_driver("xense", _create_xense_pair)


__all__ = [
    "MotorDriverFactory",
    "MotorDriverRequest",
    "MotorSession",
    "TactileDriverFactory",
    "TactileDriverRequest",
    "motor_driver_factory",
    "register_motor_driver",
    "register_tactile_driver",
    "tactile_driver_factory",
]
