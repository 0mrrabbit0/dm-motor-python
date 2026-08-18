"""Safe, verified commissioning for a new DaMiao motor.

This module changes communication parameters only.  Mechanical zero and
gripper calibration deliberately remain separate commissioning operations.
"""

import time
from collections.abc import Callable
from dataclasses import asdict, dataclass
from typing import Any

from .device import DmCommunicationError, DmDevice

RID_MASTER_ID = 7
RID_CAN_ID = 8
RID_CONTROL_MODE = 10
RID_CAN_BAUD = 35

FACTORY_CAN_ID = 0x01
TARGET_CONTROL_MODE = 1
CAN_BAUD_CLASSIC_1M = 4
CAN_BAUD_FD_1M_5M = 9

_PARAMETER_NAMES = {
    RID_MASTER_ID: "MST_ID",
    RID_CAN_ID: "ESC_ID",
    RID_CONTROL_MODE: "CTRL_MODE",
    RID_CAN_BAUD: "CAN_BR",
}
_COMMUNICATION_PROFILES = (
    (1_000_000, 5_000_000, "CAN-FD 1M/5M"),
    (1_000_000, 1_000_000, "CAN 1M"),
)
_TARGET_PROFILES = {
    "usb2fdcan": (1_000_000, 5_000_000, CAN_BAUD_FD_1M_5M, "CAN-FD 1M/5M"),
    "usb2can": (1_000_000, 1_000_000, CAN_BAUD_CLASSIC_1M, "CAN 1M"),
}

ProgressCallback = Callable[[str, str], None]
DeviceFactory = Callable[[], DmDevice]


@dataclass(frozen=True)
class MotorCommissioningResult:
    """Verified communication baseline written to one DaMiao motor."""

    source_profile: str
    adapter_type: str
    target_profile: str
    source_can_id: int
    target_can_id: int
    target_master_id: int
    control_mode: int
    can_baud_code: int
    changed: bool
    verified: bool

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable result for application boundaries."""

        return asdict(self)


def _validate_can_id(value: int, name: str) -> int:
    value = int(value)
    if not 0 <= value <= 0x7FF:
        raise ValueError(f"{name} must be between 0x000 and 0x7FF")
    return value


def _progress(callback: ProgressCallback | None, phase: str, message: str) -> None:
    if callback is not None:
        callback(phase, message)


def _close_quietly(device: DmDevice | None) -> None:
    if device is None:
        return
    try:
        device.close()
    except Exception:
        pass


def _read_parameters(device: DmDevice, can_id: int) -> dict[int, int]:
    return {
        register_id: device.read_param_value(
            can_id,
            register_id,
            timeout_s=0.6,
        )
        for register_id in _PARAMETER_NAMES
    }


def _disable_all_modes(device: DmDevice, can_id: int, sleep_fn: Callable[[float], None]) -> None:
    """Disable without assuming the motor's currently configured control mode."""

    for offset in (
        device.MIT_OFFSET,
        device.POS_VEL_OFFSET,
        device.VEL_OFFSET,
        device.POS_FORCE_OFFSET,
    ):
        for _ in range(2):
            device.disable(can_id, mode_offset=offset)
            sleep_fn(0.004)


def _probe_motor(
    *,
    target_can_id: int,
    adapter_serial: str | None,
    adapter_type: str,
    serial_port: str | None,
    serial_baud_hz: int,
    device_factory: DeviceFactory,
) -> tuple[DmDevice, int, str, str]:
    candidates = tuple(dict.fromkeys((target_can_id, FACTORY_CAN_ID)))
    failures: list[str] = []
    profiles = _COMMUNICATION_PROFILES
    if adapter_type == "usb2can":
        profiles = tuple(profile for profile in profiles if profile[1] == 1_000_000)
    for nominal_baud, data_baud, profile_name in profiles:
        for candidate_id in candidates:
            device = device_factory()
            try:
                device.open(
                    nom_baud_hz=nominal_baud,
                    dat_baud_hz=data_baud,
                    sn=adapter_serial,
                    adapter_type=adapter_type,
                    serial_port=serial_port,
                    serial_baud_hz=serial_baud_hz,
                )
                device.read_param_value(
                    candidate_id,
                    RID_CAN_ID,
                    timeout_s=0.45,
                )
            except Exception as exc:
                failures.append(
                    f"{profile_name} / 0x{candidate_id:X}: {exc}"
                )
                _close_quietly(device)
                continue
            resolved_adapter = getattr(device, "adapter_type", None)
            if resolved_adapter not in _TARGET_PROFILES:
                _close_quietly(device)
                raise DmCommunicationError(
                    f"unsupported DaMiao adapter type reported by driver: {resolved_adapter!r}"
                )
            return device, candidate_id, profile_name, resolved_adapter
    detail = failures[-1] if failures else "no probe attempted"
    if adapter_type == "usb2can" or any("USB2CAN" in row for row in failures):
        recovery = (
            "已检测到传统 USB2CAN，但电机在经典 CAN 1M 下没有应答。"
            "如果该电机此前配置为 CAN-FD 1M/5M，USB2CAN 无法与它通信；"
            "需要临时使用 USB2FDCAN 或达妙工具将 CAN_BR 改回 CAN 1M。"
        )
    else:
        recovery = "请检查 DM USB 适配器与总线接线。"
    raise DmCommunicationError(
        "未找到可初始化的达妙电机。请确认只连接一个电机、已上电，"
        f"{recovery}最后一次探测：{detail}"
    )


def _save_from_possible_addresses(
    device: DmDevice,
    source_can_id: int,
    target_can_id: int,
    sleep_fn: Callable[[float], None],
) -> None:
    # Firmware versions differ on whether ESC_ID becomes active immediately or
    # after reboot.  Addressing both the old and new ID makes the save phase
    # deterministic without sending any motion command.
    for can_id in dict.fromkeys((target_can_id, source_can_id)):
        try:
            device.save_params(can_id)
            sleep_fn(0.08)
        except DmCommunicationError:
            # The other address may already be the active one.  Final readback
            # after reconnect is the authoritative success criterion.
            continue


def _verify_feedback(
    device: DmDevice,
    *,
    can_id: int,
    master_id: int,
    sleep_fn: Callable[[float], None],
) -> None:
    """Verify MIT feedback using a zero-output command that cannot move the jaws."""

    _disable_all_modes(device, can_id, sleep_fn)
    _, previous_time = device.get_feedback_snapshot(master_id)
    try:
        for _ in range(3):
            device.enable(can_id)
            sleep_fn(0.005)
        for _ in range(12):
            device.control_mit(can_id, kp=0.0, kd=1.0, q=0.0, dq=0.0, tau=0.0)
            sleep_fn(0.01)
            feedback, received_time = device.get_feedback_snapshot(master_id)
            if (
                feedback is not None
                and received_time is not None
                and (previous_time is None or received_time > previous_time)
            ):
                if feedback.get("err") not in (0, 1):
                    raise DmCommunicationError(
                        f"motor feedback reports error {feedback.get('err')}"
                    )
                return
        raise DmCommunicationError(
            f"未收到目标反馈 ID 0x{master_id:X} 的新电机反馈"
        )
    finally:
        try:
            for _ in range(3):
                device.disable(can_id)
                sleep_fn(0.005)
        except Exception:
            pass


def commission_damiao_motor(
    *,
    target_can_id: int,
    target_master_id: int,
    adapter_serial: str | None = None,
    adapter_type: str = "auto",
    serial_port: str | None = None,
    serial_baud_hz: int = 921_600,
    progress: ProgressCallback | None = None,
    device_factory: DeviceFactory = DmDevice,
    sleep_fn: Callable[[float], None] = time.sleep,
) -> MotorCommissioningResult:
    """Configure and verify the SDK communication baseline for one motor.

    The operation writes ``ESC_ID``, ``MST_ID``, ``CTRL_MODE=MIT`` and the CAN
    profile appropriate for the detected adapter to motor flash. It never
    writes the motor zero or issues a non-zero motion command.
    """

    target_can_id = _validate_can_id(target_can_id, "target_can_id")
    target_master_id = _validate_can_id(target_master_id, "target_master_id")
    if target_can_id == target_master_id:
        raise ValueError("target_can_id and target_master_id must be different")

    adapter_type = DmDevice._normalize_adapter_type(adapter_type)
    _progress(progress, "probing", "正在识别 USB2CAN / USB2FDCAN 并探测电机")
    device, source_can_id, source_profile, resolved_adapter = _probe_motor(
        target_can_id=target_can_id,
        adapter_serial=adapter_serial,
        adapter_type=adapter_type,
        serial_port=serial_port,
        serial_baud_hz=serial_baud_hz,
        device_factory=device_factory,
    )
    target_nominal, target_data, target_can_baud, target_profile = _TARGET_PROFILES[
        resolved_adapter
    ]
    initial: dict[int, int]
    try:
        _progress(progress, "reading", "已找到电机，正在读取当前通信参数")
        initial = _read_parameters(device, source_can_id)
        desired = {
            RID_MASTER_ID: target_master_id,
            RID_CAN_ID: target_can_id,
            RID_CONTROL_MODE: TARGET_CONTROL_MODE,
            RID_CAN_BAUD: target_can_baud,
        }
        changed = initial != desired
        if changed:
            _progress(
                progress,
                "disabling",
                "正在禁用所有控制模式，确保无运动输出",
            )
            _disable_all_modes(device, source_can_id, sleep_fn)
            _progress(
                progress,
                "writing",
                f"正在写入反馈 ID、MIT 模式与 {target_profile} 参数",
            )
            # ESC_ID is deliberately written last so earlier transactions keep
            # using the known source address.
            for register_id in (
                RID_MASTER_ID,
                RID_CONTROL_MODE,
                RID_CAN_BAUD,
                RID_CAN_ID,
            ):
                if initial[register_id] == desired[register_id]:
                    continue
                device.write_param_verified(
                    source_can_id,
                    register_id,
                    desired[register_id],
                    timeout_s=0.7,
                    acknowledgement_can_ids=(source_can_id, target_can_id)
                    if register_id == RID_CAN_ID
                    else None,
                )
            _progress(progress, "saving", "正在保存到电机 Flash")
            _save_from_possible_addresses(
                device,
                source_can_id,
                target_can_id,
                sleep_fn,
            )
    finally:
        _close_quietly(device)

    _progress(progress, "restarting", f"正在按 {target_profile} 参数重新连接")
    sleep_fn(1.0)
    verified_device = device_factory()
    try:
        verified_device.open(
            nom_baud_hz=target_nominal,
            dat_baud_hz=target_data,
            sn=adapter_serial,
            adapter_type=resolved_adapter,
            serial_port=serial_port,
            serial_baud_hz=serial_baud_hz,
        )
        deadline = time.monotonic() + 3.0
        verified: dict[int, int] | None = None
        last_error: Exception | None = None
        while time.monotonic() < deadline:
            try:
                verified = _read_parameters(verified_device, target_can_id)
                break
            except Exception as exc:
                last_error = exc
                sleep_fn(0.15)
        if verified is None:
            raise DmCommunicationError(
                f"参数已写入，但无法使用 {target_profile} 重新连接；"
                "请重新上电后重试"
            ) from last_error
        mismatches = {
            _PARAMETER_NAMES[register_id]: (desired[register_id], actual)
            for register_id, actual in verified.items()
            if actual != desired[register_id]
        }
        if mismatches:
            formatted = ", ".join(
                f"{name} expected={expected} actual={actual}"
                for name, (expected, actual) in mismatches.items()
            )
            raise DmCommunicationError(f"电机参数回读不一致：{formatted}")
        _progress(progress, "verifying", "参数回读通过，正在验证零输出 MIT 反馈")
        _verify_feedback(
            verified_device,
            can_id=target_can_id,
            master_id=target_master_id,
            sleep_fn=sleep_fn,
        )
    finally:
        _close_quietly(verified_device)

    _progress(
        progress,
        "complete",
        "新电机初始化完成，可连接夹爪并进行机械标定",
    )
    return MotorCommissioningResult(
        source_profile=source_profile,
        adapter_type=resolved_adapter,
        target_profile=target_profile,
        source_can_id=source_can_id,
        target_can_id=target_can_id,
        target_master_id=target_master_id,
        control_mode=TARGET_CONTROL_MODE,
        can_baud_code=target_can_baud,
        changed=changed,
        verified=True,
    )


__all__ = [
    "MotorCommissioningResult",
    "commission_damiao_motor",
]
