"""Python wrapper for DaMiao motor control via USB2CAN/USB2FDCAN.

Uses either the classic serial bridge or the vendor ``usb_class`` driver.
Supports MIT, POS_VEL, VEL, and POS_FORCE control modes.
"""
import glob
import math
import os
import platform
import struct
import sys
import sysconfig
import threading
import time
from dataclasses import dataclass
from enum import IntEnum

from .usb2can import (
    DEFAULT_SERIAL_BAUD_HZ,
    Usb2CanSerialAdapter,
    find_usb2can_port,
)

# ---------- Locate and import usb_class driver ----------

def _install_pyusb_clear_halt_compat() -> None:
    """Provide the legacy endpoint helper expected by the vendor driver."""
    import usb.util

    if hasattr(usb.util, "clear_halt"):
        return

    def clear_halt(device, endpoint):
        return device.clear_halt(endpoint)

    usb.util.clear_halt = clear_halt


def _find_usb_class_dir() -> str:
    pkg_dir = os.path.dirname(os.path.abspath(__file__))
    proj_root = os.path.abspath(
        os.path.join(pkg_dir, "..", "..", "..", "..", "..")
    )
    machine = platform.machine()
    arch_map = {"x86_64": "x86_64", "aarch64": "arm64", "arm64": "arm64"}
    arch = arch_map.get(machine, machine)
    candidates = [
        # Binary wheel layout used by packaging/setup.py.
        os.path.join(pkg_dir, "_vendor", arch),
        # Source checkout layout used during development.
        os.path.join(proj_root, "third_party", "dm_device_sdk", "linux", arch),
        os.path.join(proj_root, "vendor", "dm_device_sdk", "linux", arch),
    ]
    for candidate in candidates:
        if glob.glob(os.path.join(candidate, "usb_class*.so")):
            return candidate
    return candidates[0]

_usb_class_dir = _find_usb_class_dir()
if _usb_class_dir not in sys.path:
    sys.path.insert(0, _usb_class_dir)


def _usb_class_import_message(error: ImportError) -> str:
    """Describe an unavailable optional USB2FDCAN vendor extension."""

    extension_suffix = sysconfig.get_config_var("EXT_SUFFIX")
    candidates = sorted(glob.glob(os.path.join(_usb_class_dir, "usb_class*.so")))
    if candidates and extension_suffix and not any(
        candidate.endswith(extension_suffix) for candidate in candidates
    ):
        bundled = ", ".join(os.path.basename(candidate) for candidate in candidates)
        return (
            "The bundled usb_class driver is incompatible with the current "
            f"Python {platform.python_version()} interpreter. This interpreter "
            f"requires a module ending in {extension_suffix}, but found: "
            f"{bundled}. Use CPython 3.10, or provide a usb_class build for "
            f"Python {sys.version_info.major}.{sys.version_info.minor}."
        )
    return (
        f"Failed to import the usb_class driver from {_usb_class_dir}. "
        "USB2FDCAN requires a driver matching this Python version and CPU "
        "architecture, plus its shared-library dependencies. "
        f"Original error: {error}"
    )


_USB_CLASS_IMPORT_ERROR: ImportError | None = None
try:
    _install_pyusb_clear_halt_compat()
    from usb_class import usb_class as _UsbClass
except ImportError as exc:
    _UsbClass = None
    _USB_CLASS_IMPORT_ERROR = ImportError(_usb_class_import_message(exc))


_DM_USB_VID = 0x34B7
_DM_USB_PID = 0x6877


def _find_dm_adapter_serial() -> str:
    """Return the serial number of the first connected DM-FDCAN adapter."""
    import usb.core
    import usb.util

    devices = list(
        usb.core.find(
            find_all=True,
            idVendor=_DM_USB_VID,
            idProduct=_DM_USB_PID,
        )
        or []
    )
    if not devices:
        raise RuntimeError(
            "DM-FDCAN adapter not found (expected USB 34b7:6877). "
            "Check the USB cable and run `lsusb | grep 34b7`."
        )

    devices.sort(key=lambda dev: (dev.bus or 0, dev.address or 0))
    read_errors = []
    for device in devices:
        try:
            serial = usb.util.get_string(device, device.iSerialNumber)
        except Exception as exc:
            read_errors.append(str(exc))
            continue
        if serial:
            return serial

    detail = f" Last USB error: {read_errors[-1]}" if read_errors else ""
    raise RuntimeError(
        "DM-FDCAN adapter was found, but its serial number could not be read. "
        "Check USB permissions/udev rules." + detail
    )


# ---------- Motor types & limits ----------

class MotorType(IntEnum):
    DM3507 = 0
    DM4310 = 1
    DM4340 = 2
    DM6006 = 3
    DM8006 = 4
    DM8009 = 5
    DM10010L = 6
    DM10010 = 7
    DMH3510 = 8
    DMH6215 = 9
    DM6248 = 10
    DMS3519 = 11
    DMG6220 = 12

# Per-type (PMAX rad, VMAX rad/s, TMAX Nm)
MOTOR_LIMITS = {
    MotorType.DM3507:   (12.5,  30.0,  1.2),
    MotorType.DM4310:   (12.5,  30.0, 10.0),
    MotorType.DM4340:   (12.5,  10.0, 28.0),
    MotorType.DM6006:   (12.5,  45.0, 12.0),
    MotorType.DM8006:   (12.5,  45.0, 20.0),
    MotorType.DM8009:   (12.5,  45.0, 54.0),
    MotorType.DM10010L: (12.5,  25.0, 20.0),
    MotorType.DM10010:  (12.5,  25.0, 50.0),
    MotorType.DMH3510:  (12.5, 200.0,  1.2),
    MotorType.DMH6215:  (12.5, 200.0,  6.0),
    MotorType.DM6248:   (12.5,  45.0, 48.0),
    MotorType.DMS3519:  ( 6.0, 200.0,  3.0),
    MotorType.DMG6220:  (12.5,  18.0, 10.0),
}

PMAX = 12.5
VMAX = 30.0
TMAX = 10.0


class CtrlMode(IntEnum):
    MIT = 1
    POS_VEL = 2
    VEL = 3
    POS_FORCE = 4


# ---------- Encode / decode helpers ----------

def _f2u(x: float, xmin: float, xmax: float, bits: int) -> int:
    span = xmax - xmin
    return max(0, min((1 << bits) - 1, int((x - xmin) / span * ((1 << bits) - 1))))


def _u2f(u: int, xmin: float, xmax: float, bits: int) -> float:
    return (u / ((1 << bits) - 1)) * (xmax - xmin) + xmin


def encode_mit(kp: float, kd: float, q: float, dq: float, tau: float,
               pmax: float = PMAX, vmax: float = VMAX, tmax: float = TMAX) -> bytes:
    kp_u = _f2u(kp, 0, 500, 12)
    kd_u = _f2u(kd, 0, 5, 12)
    q_u = _f2u(q, -pmax, pmax, 16)
    dq_u = _f2u(dq, -vmax, vmax, 12)
    tau_u = _f2u(tau, -tmax, tmax, 12)
    return bytes([
        (q_u >> 8) & 0xff,
        q_u & 0xff,
        dq_u >> 4,
        ((dq_u & 0xf) << 4) | ((kp_u >> 8) & 0xf),
        kp_u & 0xff,
        kd_u >> 4,
        ((kd_u & 0xf) << 4) | ((tau_u >> 8) & 0xf),
        tau_u & 0xff,
    ])


def decode_feedback(payload, pmax: float = PMAX, vmax: float = VMAX,
                    tmax: float = TMAX):
    if hasattr(payload, 'data'):
        d = payload.data
    else:
        d = payload
    err = (d[0] >> 4) & 0xf
    q_u = (d[1] << 8) | d[2]
    dq_u = (d[3] << 4) | (d[4] >> 4)
    tau_u = ((d[4] & 0xf) << 8) | d[5]
    q = _u2f(q_u, -pmax, pmax, 16)
    dq = _u2f(dq_u, -vmax, vmax, 12)
    tau = _u2f(tau_u, -tmax, tmax, 12)
    t_mos = d[6]
    t_rotor = d[7]
    return dict(err=err, q=q, dq=dq, tau=tau, t_mos=t_mos, t_rotor=t_rotor)


def encode_pos_force(p_des: float, v_des: float, i_des: float) -> bytes:
    """Encode POS_FORCE frame: position + velocity limit + current limit."""
    v_u16 = max(0, min(0xFFFF, int(v_des * 100)))
    i_u16 = max(0, min(10000, int(i_des * 10000)))
    return struct.pack('<f', p_des) + struct.pack('<HH', v_u16, i_u16)


def encode_pos_vel(pos: float, vel: float) -> bytes:
    """Encode POS_VEL frame: position + velocity setpoint."""
    if math.isnan(pos) or math.isinf(pos) or math.isnan(vel) or math.isinf(vel):
        raise ValueError(f"pos_vel params must be finite: pos={pos}, vel={vel}")
    return struct.pack('<ff', pos, vel)


# ---------- High-level wrapper ----------

# Kept for backward compat — unused by the new usb_class backend
REC_CALLBACK = None


class DmCommunicationError(RuntimeError):
    """The DaMiao CAN adapter failed to transmit a command."""


@dataclass(frozen=True)
class ParameterReply:
    """One acknowledged motor parameter transaction."""

    can_id: int
    operation: int
    register_id: int
    value: int


class DmDevice:
    """Motor controller with an auto-selected DaMiao adapter transport."""

    MIT_OFFSET = 0x000
    POS_VEL_OFFSET = 0x100
    VEL_OFFSET = 0x200
    POS_FORCE_OFFSET = 0x300

    def __init__(self, motor_type: MotorType = MotorType.DM4310):
        self.motor_type = motor_type
        self.pmax, self.vmax, self.tmax = MOTOR_LIMITS[motor_type]
        self._latest = {}
        self._latest_time = {}
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._parameter_condition = threading.Condition()
        self._parameter_sequence = 0
        self._parameter_replies: dict[
            tuple[int, int, int], tuple[int, ParameterReply]
        ] = {}
        self._hw = None
        self._adapter_type = None
        self._serial_port = None
        self._serial_baud_hz = DEFAULT_SERIAL_BAUD_HZ
        self.sent_count = 0
        self.err_count = 0
        self.last_communication_error = None

    def _on_rx(self, frame):
        """Callback from either DaMiao adapter when a CAN frame is received."""
        cid = frame.head.id
        data = getattr(frame, "data", getattr(frame, "payload", ()))
        try:
            payload = bytes(data[:8])
        except Exception:
            return
        parameter_can_id = (
            payload[0] | (payload[1] << 8) if len(payload) >= 2 else 0x1000
        )
        is_parameter_reply = (
            len(payload) >= 8
            and payload[2] in (0x33, 0x55)
            and parameter_can_id <= 0x7FF
        )
        if is_parameter_reply:
            reply = ParameterReply(
                can_id=parameter_can_id,
                operation=payload[2],
                register_id=payload[3],
                value=(
                    payload[4]
                    | (payload[5] << 8)
                    | (payload[6] << 16)
                    | (payload[7] << 24)
                ),
            )
            with self._parameter_condition:
                self._parameter_sequence += 1
                self._parameter_replies[
                    (reply.operation, reply.can_id, reply.register_id)
                ] = (self._parameter_sequence, reply)
                self._parameter_condition.notify_all()
            return
        if cid == 0x7FF:
            return
        try:
            fb = decode_feedback(frame, self.pmax, self.vmax, self.tmax)
        except Exception:
            return
        received_s = time.monotonic()
        with self._lock:
            self._latest[cid] = fb
            self._latest_time[cid] = received_s

    @staticmethod
    def _normalize_adapter_type(value: str | None) -> str:
        aliases = {
            None: "auto",
            "": "auto",
            "auto": "auto",
            "usb2fdcan": "usb2fdcan",
            "fdcan": "usb2fdcan",
            "canfd": "usb2fdcan",
            "usb2can": "usb2can",
            "serial": "usb2can",
            "dm-serial": "usb2can",
        }
        key = None if value is None else str(value).strip().lower()
        try:
            return aliases[key]
        except KeyError as exc:
            raise ValueError(
                "adapter_type must be auto, usb2fdcan, or usb2can"
            ) from exc

    @property
    def adapter_type(self) -> str | None:
        """Resolved adapter transport after :meth:`open`."""

        return self._adapter_type

    @property
    def adapter_serial(self) -> str | None:
        return getattr(self, "_sn", None)

    @property
    def serial_port(self) -> str | None:
        return self._serial_port

    def open(
        self,
        nom_baud_hz: int = 1_000_000,
        dat_baud_hz: int | None = None,
        sn: str = None,
        *,
        adapter_type: str = "auto",
        serial_port: str | None = None,
        serial_baud_hz: int = DEFAULT_SERIAL_BAUD_HZ,
        **_kwargs,
    ):
        """Open a DaMiao USB adapter.

        Args:
            nom_baud_hz: arbitration baud rate (default 1M)
            dat_baud_hz: CAN-FD data rate. ``None`` selects 5M for USB2FDCAN
                and classic 1M for USB2CAN.
            sn: adapter serial number (auto-detect if None)
            adapter_type: ``auto``, ``usb2fdcan`` or ``usb2can``
            serial_port: explicit USB2CAN device such as ``/dev/ttyACM0``
            serial_baud_hz: USB2CAN host serial rate (must be 921600)
        """
        if self._hw is not None:
            raise RuntimeError("DaMiao adapter is already open")
        selected = self._normalize_adapter_type(adapter_type)
        usb2can_port = None
        fdcan_error = None
        usb2can_error = None

        if selected == "auto" and serial_port is not None:
            selected = "usb2can"
        elif selected == "auto" and sn is not None:
            try:
                usb2can_port = find_usb2can_port(sn)
            except Exception as exc:
                usb2can_error = exc
                selected = "usb2fdcan"
            else:
                selected = "usb2can"
        elif selected == "auto":
            try:
                sn = _find_dm_adapter_serial()
            except Exception as exc:
                fdcan_error = exc
                try:
                    usb2can_port = find_usb2can_port()
                except Exception as serial_exc:
                    usb2can_error = serial_exc
                    raise RuntimeError(
                        "no supported DaMiao adapter found. "
                        f"USB2FDCAN: {fdcan_error}; USB2CAN: {usb2can_error}"
                    ) from serial_exc
                selected = "usb2can"
            else:
                selected = "usb2fdcan"

        nominal = int(nom_baud_hz)
        if nominal != 1_000_000:
            raise ValueError(
                f"the supported DaMiao baseline requires CAN 1M, got {nominal}"
            )

        if selected == "usb2can":
            effective_data = nominal if dat_baud_hz is None else int(dat_baud_hz)
            if effective_data != nominal:
                raise ValueError(
                    "USB2CAN supports classic CAN 1M only; CAN-FD data baud "
                    f"{effective_data} is not available"
                )
            if usb2can_port is None:
                usb2can_port = find_usb2can_port(sn, explicit_port=serial_port)
            self._sn = usb2can_port.serial_number or sn
            self._serial_port = usb2can_port.device
            self._serial_baud_hz = int(serial_baud_hz)
            self._hw = Usb2CanSerialAdapter(
                usb2can_port.device,
                self._serial_baud_hz,
            )
        else:
            if serial_port is not None:
                raise ValueError("serial_port is valid only for adapter_type='usb2can'")
            if _UsbClass is None:
                assert _USB_CLASS_IMPORT_ERROR is not None
                raise ImportError(str(_USB_CLASS_IMPORT_ERROR)) from _USB_CLASS_IMPORT_ERROR
            effective_data = 5_000_000 if dat_baud_hz is None else int(dat_baud_hz)
            if sn is None:
                sn = _find_dm_adapter_serial()
            self._sn = sn
            self._serial_port = None
            self._hw = _UsbClass(nominal, effective_data, sn)

        self._adapter_type = selected
        self._nom_baud = nominal
        self._dat_baud = effective_data
        time.sleep(0.5)
        self._hw.setFrameCallback(lambda val: self._on_rx(val))
        time.sleep(0.2)
        if selected == "usb2can":
            detail = (
                f"port={self._serial_port}, SN={self._sn or 'unknown'}, "
                f"serial={self._serial_baud_hz}, CAN={nominal // 1000}K"
            )
        else:
            detail = (
                f"SN={self._sn}, baud={nominal // 1000}K/"
                f"{effective_data // 1000}K"
            )
        print(f"[DM] opened {selected}, {detail}", file=sys.stderr)

    def close(self):
        if self._hw is not None:
            try:
                self._hw.close()
            except Exception:
                pass
            self._hw = None
            self._adapter_type = None

    def reset(self, pause_s: float = 4.0):
        """Reset the CAN bus by closing and reopening the USB adapter.

        The pause lets the motor's comm timeout fire, which transitions
        it from error → disabled. After reopening, explicit disable
        commands clear any remaining error latch.
        """
        sn = self._sn
        nom = self._nom_baud
        dat = self._dat_baud
        adapter_type = self._adapter_type
        serial_port = self._serial_port
        serial_baud_hz = self._serial_baud_hz
        print(f"[DM] Resetting CAN bus (pause {pause_s}s)...", file=sys.stderr)
        self.close()
        time.sleep(pause_s)
        self.open(
            nom_baud_hz=nom,
            dat_baud_hz=dat,
            sn=sn,
            adapter_type=adapter_type,
            serial_port=serial_port,
            serial_baud_hz=serial_baud_hz,
        )
        # Clear error latch → disable → enable sequence
        for can_id in [0x01, 0x02, 0x03]:
            for _ in range(5):
                self.clear_error(can_id)
                time.sleep(0.005)
            for _ in range(5):
                self.disable(can_id)
                time.sleep(0.005)
        time.sleep(0.5)
        print("[DM] CAN bus reset complete.", file=sys.stderr)

    def send(self, can_id: int, payload, **_kwargs):
        """Send a CAN frame."""
        if isinstance(payload, bytes):
            payload = list(payload)
        if self._hw is None:
            raise DmCommunicationError("DaMiao CAN adapter is not open")

        # MIT frames are idempotent state commands.  The vendor extension
        # clears a timed-out bulk endpoint, but its exception path then reads
        # an uninitialised ``bytes_written`` local.  Retry that exact failure
        # once, after endpoint recovery, and surface any repeated failure.
        with self._send_lock:
            for attempt in range(2):
                try:
                    if self._adapter_type == "usb2can":
                        self._hw.send_frame(payload, can_id)
                    else:
                        self._hw.fdcanFrameSend(payload, can_id)
                except Exception as exc:
                    self.err_count += 1
                    detail = f"{type(exc).__name__}: {exc}"
                    self.last_communication_error = detail
                    vendor_write_bug = (
                        self._adapter_type != "usb2can"
                        and isinstance(exc, UnboundLocalError)
                        and "bytes_written" in str(exc)
                    )
                    if attempt == 0 and vendor_write_bug:
                        time.sleep(0.002)
                        continue
                    raise DmCommunicationError(
                        f"failed to send CAN frame 0x{can_id:X} via "
                        f"{self._adapter_type or 'DaMiao adapter'} "
                        f"after {attempt + 1} attempt(s): {detail}"
                    ) from exc
                else:
                    self.sent_count += 1
                    return

    # --- DM motor enable/disable/clear ---
    def enable(self, can_id: int, mode_offset: int = MIT_OFFSET):
        self.send(can_id + mode_offset, [0xff]*7 + [0xfc])

    def disable(self, can_id: int, mode_offset: int = MIT_OFFSET):
        self.send(can_id + mode_offset, [0xff]*7 + [0xfd])

    def clear_error(self, can_id: int, mode_offset: int = MIT_OFFSET):
        """Send clear-error command (0xFB). Clears latched fault states."""
        self.send(can_id + mode_offset, [0xff]*7 + [0xfb])

    # --- MIT mode (CTRL_MODE=1) ---
    def control_mit(self, can_id: int, kp: float, kd: float,
                    q: float, dq: float, tau: float):
        self.send(can_id + self.MIT_OFFSET,
                  list(encode_mit(kp, kd, q, dq, tau,
                                  self.pmax, self.vmax, self.tmax)))

    # --- POS_VEL mode (CTRL_MODE=2) ---
    def control_pos_vel(self, can_id: int, pos: float, vel: float):
        self.send(can_id + self.POS_VEL_OFFSET,
                  list(encode_pos_vel(pos, vel)))

    # --- VEL mode (CTRL_MODE=3) ---
    def control_vel(self, can_id: int, vel_radps: float):
        self.send(can_id + self.VEL_OFFSET,
                  list(struct.pack('<f', vel_radps)))

    # --- POS_FORCE mode (CTRL_MODE=4) ---
    def control_pos_force(self, can_id: int, p_des: float,
                          v_des: float, i_des: float):
        self.send(can_id + self.POS_FORCE_OFFSET,
                  list(encode_pos_force(p_des, v_des, i_des)))

    # --- Feedback ---
    def get_feedback(self, mst_id: int):
        with self._lock:
            return self._latest.get(mst_id)

    def get_feedback_snapshot(self, mst_id: int):
        """Return the latest feedback and its host receive timestamp.

        ``get_feedback()`` intentionally remains backward compatible and may
        return a cached frame indefinitely.  Control watchdogs must use this
        method so repeatedly reading that cache is not mistaken for receiving
        new motor feedback.
        """
        with self._lock:
            return self._latest.get(mst_id), self._latest_time.get(mst_id)

    # --- Zero position ---
    def set_zero(self, can_id: int, mode_offset: int = MIT_OFFSET):
        self.send(can_id + mode_offset, [0xff] * 7 + [0xfe])

    # --- Motor parameter read/write/save ---
    def write_param(self, can_id: int, rid: int, value_u32: int):
        idl = can_id & 0xff
        idh = (can_id >> 8) & 0xff
        v = value_u32 & 0xffffffff
        self.send(0x7FF, [
            idl, idh, 0x55, rid,
            v & 0xff, (v >> 8) & 0xff, (v >> 16) & 0xff, (v >> 24) & 0xff,
        ])

    def read_param(self, can_id: int, rid: int):
        idl = can_id & 0xff
        idh = (can_id >> 8) & 0xff
        self.send(0x7FF, [idl, idh, 0x33, rid, 0, 0, 0, 0])

    def _wait_parameter_reply(
        self,
        *,
        operation: int,
        can_ids: tuple[int, ...],
        register_id: int,
        after_sequence: int,
        timeout_s: float,
    ) -> ParameterReply:
        deadline = time.monotonic() + timeout_s
        keys = tuple((operation, can_id, register_id) for can_id in can_ids)
        with self._parameter_condition:
            while True:
                received = [
                    reply
                    for key in keys
                    if (reply := self._parameter_replies.get(key)) is not None
                    and reply[0] > after_sequence
                ]
                if received:
                    return max(received, key=lambda item: item[0])[1]
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    operation_name = "read" if operation == 0x33 else "write"
                    formatted_ids = "/".join(f"0x{value:X}" for value in can_ids)
                    raise DmCommunicationError(
                        f"timed out waiting for parameter {operation_name} ACK: "
                        f"CAN_ID={formatted_ids}, RID={register_id}"
                    )
                self._parameter_condition.wait(remaining)

    def read_param_value(
        self,
        can_id: int,
        register_id: int,
        *,
        timeout_s: float = 0.5,
    ) -> int:
        """Read one motor parameter and require a matching fresh response."""

        with self._parameter_condition:
            sequence = self._parameter_sequence
        self.read_param(can_id, register_id)
        return self._wait_parameter_reply(
            operation=0x33,
            can_ids=(can_id,),
            register_id=register_id,
            after_sequence=sequence,
            timeout_s=timeout_s,
        ).value

    def write_param_verified(
        self,
        can_id: int,
        register_id: int,
        value: int,
        *,
        timeout_s: float = 0.5,
        acknowledgement_can_ids: tuple[int, ...] | None = None,
    ) -> int:
        """Write one motor parameter and require an ACK with the same value."""

        with self._parameter_condition:
            sequence = self._parameter_sequence
        self.write_param(can_id, register_id, value)
        stored = self._wait_parameter_reply(
            operation=0x55,
            can_ids=acknowledgement_can_ids or (can_id,),
            register_id=register_id,
            after_sequence=sequence,
            timeout_s=timeout_s,
        ).value
        expected = value & 0xFFFFFFFF
        if stored != expected:
            raise DmCommunicationError(
                f"parameter write verification failed: CAN_ID=0x{can_id:X}, "
                f"RID={register_id}, expected={expected}, acknowledged={stored}"
            )
        return stored

    def save_params(self, can_id: int):
        idl = can_id & 0xff
        idh = (can_id >> 8) & 0xff
        self.send(0x7FF, [idl, idh, 0xAA, 0x01, 0, 0, 0, 0])

    def switch_ctrl_mode(self, can_id: int, mode: CtrlMode):
        self.write_param(can_id, 10, int(mode))
