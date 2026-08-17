#!/usr/bin/env python3
"""Validate the pinned DM + Xense runtime without opening hardware."""

from __future__ import annotations

import ctypes.util
import importlib.metadata
import os
import platform
import subprocess
import sys
from dataclasses import dataclass

from dm_gripper._version import __version__ as SDK_VERSION


@dataclass(frozen=True)
class Requirement:
    distribution: str
    expected: str


REQUIRED_PYTHON = (3, 10, 12)
REQUIRED_MACHINE = "x86_64"
REQUIRED_GLIBC = (2, 31)
REQUIREMENTS = (
    Requirement("dm-gripper-sdk", SDK_VERSION),
    Requirement("PyUSB", "1.3.1"),
    Requirement("xensesdk", "2.1.2"),
    Requirement("numpy", "2.2.4"),
    Requirement("opencv-python", "4.12.0.88"),
    Requirement("onnxruntime-gpu", "1.20.0"),
)


def _is_inside_environment(path: str) -> bool:
    return os.path.realpath(path).startswith(os.path.realpath(sys.prefix) + os.sep)


def _version_tuple(value: str) -> tuple[int, ...]:
    return tuple(int(part) for part in value.split(".") if part.isdigit())


def _check(condition: bool, success: str, failure: str) -> bool:
    print(f"[{'OK' if condition else 'FAIL'}] {success if condition else failure}")
    return condition


def main() -> int:
    ok = True

    current_python = sys.version_info[:3]
    ok &= _check(
        current_python == REQUIRED_PYTHON,
        f"CPython {platform.python_version()}",
        f"CPython {platform.python_version()} (required 3.10.12)",
    )
    try:
        os_release = platform.freedesktop_os_release()
    except OSError:
        os_release = {}
    os_name = os_release.get("ID", "unknown")
    os_version = os_release.get("VERSION_ID", "unknown")
    os_ok = os_name == "ubuntu" and os_version == "22.04"
    ok &= _check(os_ok, "Ubuntu 22.04", f"{os_name} {os_version} (required Ubuntu 22.04)")
    ok &= _check(
        platform.machine() == REQUIRED_MACHINE,
        f"architecture {REQUIRED_MACHINE}",
        f"architecture {platform.machine()} (required {REQUIRED_MACHINE})",
    )

    libc_name, libc_version = platform.libc_ver()
    libc_ok = libc_name == "glibc" and _version_tuple(libc_version) >= REQUIRED_GLIBC
    ok &= _check(
        libc_ok,
        f"glibc {libc_version}",
        f"{libc_name or 'unknown libc'} {libc_version or 'unknown'} "
        "(required glibc >=2.31)",
    )
    libusb = ctypes.util.find_library("usb-1.0")
    ok &= _check(
        libusb is not None,
        f"libusb available as {libusb}",
        "libusb-1.0 runtime library not found",
    )

    for requirement in REQUIREMENTS:
        try:
            installed = importlib.metadata.version(requirement.distribution)
        except importlib.metadata.PackageNotFoundError:
            installed = None
        ok &= _check(
            installed == requirement.expected,
            f"{requirement.distribution} {installed}",
            f"{requirement.distribution} {installed or 'not installed'} "
            f"(required {requirement.expected})",
        )

    for module_name in ("dm_gripper", "dm_motor", "usb", "xensesdk"):
        try:
            module = __import__(module_name)
            module_path = str(module.__file__)
        except (ImportError, OSError) as exc:
            module_path = f"unavailable: {exc}"
        ok &= _check(
            _is_inside_environment(module_path),
            f"{module_name} loaded from {module_path}",
            f"{module_name} is not loaded from active environment: {module_path}",
        )

    try:
        import onnxruntime as ort
    except ImportError:
        providers: list[str] = []
    else:
        providers = ort.get_available_providers()

    cuda_listed = "CUDAExecutionProvider" in providers
    ok &= _check(
        cuda_listed,
        "ONNX Runtime CUDAExecutionProvider is installed",
        f"CUDAExecutionProvider is not installed; providers={providers}",
    )

    cuda_runtime_ok = False
    cuda_error = "onnxruntime-gpu is unavailable"
    if cuda_listed:
        try:
            cuda_library = os.path.join(
                os.path.dirname(ort.__file__),
                "capi",
                "libonnxruntime_providers_cuda.so",
            )
            result = subprocess.run(
                ("ldd", cuda_library),
                check=False,
                capture_output=True,
                text=True,
            )
            missing = [line.strip() for line in result.stdout.splitlines() if "not found" in line]
            cuda_runtime_ok = result.returncode == 0 and not missing
            cuda_error = "; ".join(missing) if missing else result.stderr.strip()
        except (OSError, AttributeError) as exc:
            cuda_error = str(exc)

    print(
        "[OK] ONNX Runtime CUDA dynamic libraries resolved"
        if cuda_runtime_ok
        else f"[WARN] CUDA inference not ready (S0 raw capture remains available): {cuda_error}"
    )

    print("Environment matches the pinned baseline." if ok else "Environment check failed.")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
