"""DaMiao USB2CAN serial-bridge transport.

The classic DaMiao USB2CAN adapter enumerates as a CDC ACM serial device
(currently USB 1a86:55d3).  It does not use the binary ``usb_class`` API used
by DM-USB2FDCAN.  This module owns the adapter-specific framing and keeps that
detail below the motor protocol layer.
"""

from __future__ import annotations

import glob
import os
import select
import termios
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

USB2CAN_USB_IDS = frozenset({(0x1A86, 0x55D3)})
DEFAULT_SERIAL_BAUD_HZ = 921_600
_TX_FRAME_LENGTH = 30
_RX_FRAME_LENGTH = 16


@dataclass(frozen=True)
class Usb2CanPort:
    """One detected DaMiao serial-bridge adapter."""

    device: str
    serial_number: str | None
    vendor_id: int
    product_id: int


@dataclass(frozen=True)
class _FrameHead:
    id: int


@dataclass(frozen=True)
class Usb2CanFrame:
    """Minimal receive-frame shape consumed by :class:`DmDevice`."""

    head: _FrameHead
    data: bytes


def _read_text(path: Path) -> str | None:
    try:
        value = path.read_text(encoding="utf-8").strip()
    except (OSError, UnicodeError):
        return None
    return value or None


def _usb_parent(tty_device: Path) -> Path | None:
    try:
        current = tty_device.resolve()
    except OSError:
        return None
    for candidate in (current, *current.parents):
        if (candidate / "idVendor").is_file() and (candidate / "idProduct").is_file():
            return candidate
    return None


def discover_usb2can_ports(
    *,
    sys_class_tty: Path = Path("/sys/class/tty"),
    dev_root: Path = Path("/dev"),
) -> tuple[Usb2CanPort, ...]:
    """Return supported DaMiao USB2CAN serial devices in stable path order."""

    ports: list[Usb2CanPort] = []
    for tty_path_text in sorted(glob.glob(str(sys_class_tty / "ttyACM*"))):
        tty_path = Path(tty_path_text)
        parent = _usb_parent(tty_path / "device")
        if parent is None:
            continue
        vendor_text = _read_text(parent / "idVendor")
        product_text = _read_text(parent / "idProduct")
        if vendor_text is None or product_text is None:
            continue
        try:
            vendor_id = int(vendor_text, 16)
            product_id = int(product_text, 16)
        except ValueError:
            continue
        if (vendor_id, product_id) not in USB2CAN_USB_IDS:
            continue
        ports.append(
            Usb2CanPort(
                device=str(dev_root / tty_path.name),
                serial_number=_read_text(parent / "serial"),
                vendor_id=vendor_id,
                product_id=product_id,
            )
        )
    return tuple(ports)


def find_usb2can_port(
    serial_number: str | None = None,
    *,
    explicit_port: str | None = None,
) -> Usb2CanPort:
    """Resolve one serial bridge, optionally by USB serial number or path."""

    ports = discover_usb2can_ports()
    if explicit_port is not None:
        requested = str(Path(explicit_port).expanduser())
        for port in ports:
            if os.path.realpath(port.device) == os.path.realpath(requested):
                if serial_number is not None and port.serial_number != serial_number:
                    raise RuntimeError(
                        f"USB2CAN at {requested} has serial {port.serial_number!r}, "
                        f"not {serial_number!r}"
                    )
                return port
        if not Path(requested).exists():
            raise RuntimeError(f"DaMiao USB2CAN serial port not found: {requested}")
        return Usb2CanPort(requested, serial_number, 0, 0)

    matches = [
        port
        for port in ports
        if serial_number is None or port.serial_number == serial_number
    ]
    if not matches:
        detail = (
            f" with serial {serial_number}" if serial_number is not None else ""
        )
        raise RuntimeError(
            "DaMiao USB2CAN adapter not found"
            f"{detail} (expected USB 1a86:55d3 on /dev/ttyACM*). "
            "Check the USB cable and dialout permissions."
        )
    if len(matches) > 1 and serial_number is None:
        choices = ", ".join(
            f"{port.device} ({port.serial_number or 'no serial'})" for port in matches
        )
        raise RuntimeError(
            "multiple DaMiao USB2CAN adapters found; set adapter_sn or "
            f"motor_options['serial_port']. Candidates: {choices}"
        )
    return matches[0]


def encode_usb2can_frame(can_id: int, payload: bytes | bytearray | list[int]) -> bytes:
    """Encode one standard CAN 2.0 data frame for the DaMiao serial bridge."""

    if not 0 <= int(can_id) <= 0x7FF:
        raise ValueError(f"classic CAN ID must be 11-bit, got 0x{int(can_id):X}")
    data = bytes(payload)
    if len(data) > 8:
        raise ValueError(f"classic CAN payload must be <= 8 bytes, got {len(data)}")

    frame = bytearray(_TX_FRAME_LENGTH)
    frame[0:2] = b"\x55\xAA"
    frame[2] = _TX_FRAME_LENGTH
    frame[3] = 0x03
    frame[4:8] = (1).to_bytes(4, "little")
    frame[8:12] = (10).to_bytes(4, "little")
    frame[12] = 0
    frame[13:17] = int(can_id).to_bytes(4, "little")
    frame[17] = 0
    frame[18] = len(data)
    frame[19] = 0
    frame[20] = 0
    frame[21 : 21 + len(data)] = data
    frame[29] = 0
    return bytes(frame)


def extract_usb2can_frames(buffer: bytearray) -> list[Usb2CanFrame]:
    """Extract complete receive frames while retaining any partial tail."""

    frames: list[Usb2CanFrame] = []
    while True:
        start = buffer.find(0xAA)
        if start < 0:
            buffer.clear()
            break
        if start:
            del buffer[:start]
        if len(buffer) < _RX_FRAME_LENGTH:
            break
        if buffer[_RX_FRAME_LENGTH - 1] != 0x55:
            del buffer[0]
            continue
        raw = bytes(buffer[:_RX_FRAME_LENGTH])
        del buffer[:_RX_FRAME_LENGTH]
        if raw[1] != 0x11:
            continue
        flags = raw[2]
        dlc = flags & 0x3F
        is_remote = bool(flags & 0x80)
        if is_remote or dlc > 8:
            continue
        can_id = int.from_bytes(raw[3:7], "little")
        frames.append(Usb2CanFrame(_FrameHead(can_id), raw[7 : 7 + dlc]))
    return frames


class Usb2CanSerialAdapter:
    """Threaded classic-CAN transport for DaMiao's CDC serial bridge."""

    def __init__(
        self,
        port: str,
        baud_hz: int = DEFAULT_SERIAL_BAUD_HZ,
        *,
        open_fn: Callable[[str, int], int] = os.open,
    ) -> None:
        if baud_hz != DEFAULT_SERIAL_BAUD_HZ:
            raise ValueError(
                "DaMiao USB2CAN requires serial baud 921600; "
                f"got {baud_hz}"
            )
        speed = getattr(termios, "B921600", None)
        if speed is None:
            raise RuntimeError("this Linux host does not expose termios B921600")
        self.port = port
        self.baud_hz = baud_hz
        self._callback: Callable[[Usb2CanFrame], None] | None = None
        self._callback_lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._stop_event = threading.Event()
        flags = os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
        if hasattr(os, "O_CLOEXEC"):
            flags |= os.O_CLOEXEC
        try:
            self._fd = open_fn(port, flags)
        except PermissionError as exc:
            raise PermissionError(
                f"permission denied opening {port}; add the user to dialout "
                "and re-login"
            ) from exc
        try:
            self._configure(speed)
        except Exception:
            os.close(self._fd)
            raise
        self._reader = threading.Thread(
            target=self._read_loop,
            name="dm-usb2can-rx",
            daemon=True,
        )
        self._reader.start()

    def _configure(self, speed: int) -> None:
        attrs = termios.tcgetattr(self._fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[3] = 0
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
        termios.tcflush(self._fd, termios.TCIOFLUSH)

    def setFrameCallback(self, callback: Callable[[Usb2CanFrame], None]) -> None:
        with self._callback_lock:
            self._callback = callback

    def send_frame(self, payload: bytes | bytearray | list[int], can_id: int) -> None:
        raw = encode_usb2can_frame(can_id, payload)
        deadline = time.monotonic() + 0.1
        view = memoryview(raw)
        with self._write_lock:
            while view:
                try:
                    written = os.write(self._fd, view)
                except BlockingIOError as exc:
                    if time.monotonic() >= deadline:
                        raise TimeoutError(
                            f"timed out writing DaMiao USB2CAN {self.port}"
                        ) from exc
                    select.select([], [self._fd], [], 0.01)
                    continue
                if written <= 0:
                    raise OSError(f"zero-byte write to DaMiao USB2CAN {self.port}")
                view = view[written:]

    def _read_loop(self) -> None:
        buffer = bytearray()
        while not self._stop_event.is_set():
            try:
                readable, _, _ = select.select([self._fd], [], [], 0.05)
            except (OSError, ValueError):
                break
            if not readable:
                continue
            try:
                chunk = os.read(self._fd, 256)
            except BlockingIOError:
                continue
            except OSError:
                break
            if not chunk:
                continue
            buffer.extend(chunk)
            for frame in extract_usb2can_frames(buffer):
                with self._callback_lock:
                    callback = self._callback
                if callback is not None:
                    try:
                        callback(frame)
                    except Exception:
                        # A malformed motor frame must not terminate reception.
                        continue

    def close(self) -> None:
        if self._stop_event.is_set():
            return
        self._stop_event.set()
        self._reader.join(timeout=0.2)
        try:
            os.close(self._fd)
        except OSError:
            pass


__all__ = [
    "DEFAULT_SERIAL_BAUD_HZ",
    "USB2CAN_USB_IDS",
    "Usb2CanFrame",
    "Usb2CanPort",
    "Usb2CanSerialAdapter",
    "discover_usb2can_ports",
    "encode_usb2can_frame",
    "extract_usb2can_frames",
    "find_usb2can_port",
]
