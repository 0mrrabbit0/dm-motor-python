"""Build the standalone Ubuntu package for DM Tactile Studio."""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
from pathlib import Path

from project_metadata import studio_version


ROOT = Path(__file__).resolve().parents[1]
VERSION = studio_version()
SOURCE_BINARY = (
    ROOT / "apps/tactile_studio/src-tauri/target/release/dm-tactile-studio"
)
OUTPUT = ROOT / "dist/studio" / f"dm-tactile-studio_{VERSION}_amd64.deb"
INSTALL_ROOT = Path("usr/lib/dm-tactile-studio")


def directory_size_kib(path: Path) -> int:
    size_bytes = sum(item.stat().st_size for item in path.rglob("*") if item.is_file())
    return max(1, (size_bytes + 1023) // 1024)


def copy_file(source: Path, destination: Path, mode: int = 0o644) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)
    destination.chmod(mode)


def write_file(destination: Path, content: str, mode: int = 0o644) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(content, encoding="utf-8")
    destination.chmod(mode)


def rendered_readme() -> str:
    source = ROOT / "packaging/README.studio.delivery.md"
    return (
        source.read_text(encoding="utf-8")
        .replace("@STUDIO_VERSION@", VERSION)
        .replace("@SDK_VERSION@", _sdk_version())
    )


def _sdk_version() -> str:
    from project_metadata import version

    return version()


def stage_python_sidecar(stage: Path) -> None:
    application = stage / INSTALL_ROOT / "apps/tactile_studio"
    copy_file(ROOT / "apps/tactile_studio/launch.py", application / "launch.py")
    for package in (stage / INSTALL_ROOT / "apps", application, application / "backend"):
        write_file(package / "__init__.py", "")
    source_package = ROOT / "apps/tactile_studio/backend/dm_gripper_studio"
    target_package = application / "backend/dm_gripper_studio"
    for source in sorted(source_package.glob("*.py")):
        copy_file(source, target_package / source.name)


def stage_desktop_files(stage: Path) -> None:
    copy_file(
        ROOT / "packaging/studio_launcher.sh",
        stage / "usr/bin/dm-tactile-studio",
        0o755,
    )
    copy_file(
        ROOT / "apps/tactile_studio/src-tauri/icons/icon.png",
        stage / "usr/share/icons/hicolor/512x512/apps/dm-tactile-studio.png",
    )
    write_file(
        stage / "usr/share/applications/dm-tactile-studio.desktop",
        """[Desktop Entry]
Type=Application
Version=1.0
Name=DM Tactile Studio
Comment=Calibrate, diagnose and control a DM tactile gripper
Exec=/usr/bin/dm-tactile-studio
TryExec=/usr/bin/dm-tactile-studio
Icon=dm-tactile-studio
Terminal=false
Categories=Development;Science;Robotics;
StartupNotify=true
StartupWMClass=dm-tactile-studio
""",
    )


def stage_debian_metadata(stage: Path) -> None:
    control_dir = stage / "DEBIAN"
    control_dir.mkdir(parents=True, exist_ok=True)
    control = f"""Package: dm-tactile-studio
Version: {VERSION}
Section: science
Priority: optional
Architecture: amd64
Maintainer: UPTEC Flexible Assembly Team
Depends: bash, libgtk-3-0, libwebkit2gtk-4.1-0, libayatana-appindicator3-1, librsvg2-2, libssl3, libxdo3
Installed-Size: {directory_size_kib(stage)}
Description: Desktop calibration and force-control application for DM grippers
 Provides mechanical and dual-tactile calibration, live visualization,
 diagnostics, position control and continuous tactile force control. The
 pinned Python, Xense and CUDA runtime is installed by the delivery installer.
"""
    write_file(control_dir / "control", control)
    write_file(
        control_dir / "postinst",
        """#!/bin/sh
set -e
if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database /usr/share/applications >/dev/null 2>&1 || true
fi
if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -q -t -f /usr/share/icons/hicolor >/dev/null 2>&1 || true
fi
""",
        0o755,
    )
    write_file(
        control_dir / "postrm",
        """#!/bin/sh
set -e
if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database /usr/share/applications >/dev/null 2>&1 || true
fi
""",
        0o755,
    )


def main() -> int:
    if not SOURCE_BINARY.is_file():
        raise SystemExit(
            "Studio release binary was not found. Build it first with:\n"
            "  cd apps/tactile_studio && npm run tauri -- build --no-bundle"
        )
    if shutil.which("dpkg-deb") is None:
        raise SystemExit("dpkg-deb is required to build the Studio package")

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="dm-tactile-studio-deb-") as temp:
        stage = Path(temp) / "root"
        copy_file(SOURCE_BINARY, stage / INSTALL_ROOT / "dm-tactile-studio-ui", 0o755)
        stage_python_sidecar(stage)
        stage_desktop_files(stage)
        write_file(stage / "usr/share/doc/dm-tactile-studio/README.md", rendered_readme())
        copy_file(ROOT / "LICENSE", stage / "usr/share/doc/dm-tactile-studio/LICENSE")
        copy_file(
            ROOT / "third_party/dm_device_sdk/NOTICE",
            stage / "usr/share/doc/dm-tactile-studio/DM_DEVICE_SDK_NOTICE",
        )
        stage_debian_metadata(stage)

        environment = os.environ.copy()
        environment.pop("LD_LIBRARY_PATH", None)
        subprocess.run(
            ["dpkg-deb", "--build", "--root-owner-group", str(stage), str(OUTPUT)],
            check=True,
            env=environment,
        )

    print(f"Studio Debian package created: {OUTPUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
