"""Wrap the binary wheel as an Ubuntu 22.04 amd64 Debian package."""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path

from project_metadata import version


ROOT = Path(__file__).resolve().parents[1]
VERSION = version()
WHEEL = ROOT / "dist" / "sdk" / (
    f"dm_gripper_sdk-{VERSION}-cp310-cp310-linux_x86_64.whl"
)
OUTPUT = ROOT / "dist" / "sdk" / f"dm-gripper-sdk_{VERSION}_amd64.deb"
PYTHON_SITE = Path("usr/lib/python3/dist-packages")


def directory_size_kib(path: Path) -> int:
    size_bytes = sum(item.stat().st_size for item in path.rglob("*") if item.is_file())
    return max(1, (size_bytes + 1023) // 1024)


def main():
    if not WHEEL.exists():
        raise SystemExit(f"Wheel not found; build it first: {WHEEL}")
    if shutil.which("dpkg-deb") is None:
        raise SystemExit("dpkg-deb is required to build the Ubuntu package")

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="dm-gripper-sdk-deb-") as temp_dir:
        stage = Path(temp_dir) / "root"
        site_packages = stage / PYTHON_SITE
        site_packages.mkdir(parents=True)
        with zipfile.ZipFile(WHEEL) as archive:
            archive.extractall(site_packages)

        doc_dir = stage / "usr/share/doc/dm-gripper-sdk"
        example_dir = doc_dir / "examples"
        example_dir.mkdir(parents=True)
        shutil.copy2(ROOT / "packaging/README.delivery.md", doc_dir / "README.md")
        shutil.copy2(ROOT / "packaging/example_usage.py", example_dir / "basic.py")
        shutil.copy2(
            ROOT / "examples/05_keyboard_position_control.py",
            example_dir / "keyboard_position_control.py",
        )
        shutil.copy2(
            ROOT / "examples/09_tactile_force_calibration.py",
            example_dir / "tactile_force_calibration.py",
        )
        shutil.copy2(
            ROOT / "examples/10_direct_tactile_force_grasp.py",
            example_dir / "direct_tactile_force_grasp.py",
        )
        shutil.copy2(
            ROOT / "examples/11_tactile_tweezer_control.py",
            example_dir / "tactile_tweezer_control.py",
        )
        shutil.copy2(
            ROOT / "examples/12_dynamic_force_target.py",
            example_dir / "dynamic_force_target.py",
        )
        shutil.copy2(
            ROOT / "examples/13_admittance_configuration.py",
            example_dir / "admittance_configuration.py",
        )

        control_dir = stage / "DEBIAN"
        control_dir.mkdir()
        installed_size = directory_size_kib(stage)
        control = f"""Package: dm-gripper-sdk
Version: {VERSION}
Section: libs
Priority: optional
Architecture: amd64
Maintainer: UPTEC Flexible Assembly Team
Depends: python3 (>= 3.10), python3 (<< 3.11), python3-usb (>= 1.2), libusb-1.0-0
Installed-Size: {installed_size}
Description: Binary Python SDK for the calibrated DM4310 gripper
	 Provides position, torque, force-limited position, and direct Xense tactile
	 force-regulation APIs. Xense tactile inference dependencies are installed
 separately from the pinned project runtime manifest.
 Built for Ubuntu 22.04 amd64 with CPython 3.10.
"""
        (control_dir / "control").write_text(control, encoding="utf-8")

        for item in stage.rglob("*"):
            item.chmod(0o755 if item.is_dir() else 0o644)

        env = os.environ.copy()
        env.pop("LD_LIBRARY_PATH", None)
        subprocess.run(
            ["dpkg-deb", "--build", "--root-owner-group", str(stage), str(OUTPUT)],
            check=True,
            env=env,
        )

    print(f"Debian package created: {OUTPUT}")


if __name__ == "__main__":
    main()
