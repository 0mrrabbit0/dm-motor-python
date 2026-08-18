"""Assemble the standalone DM Tactile Studio delivery archive."""

from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import tarfile
import tempfile
import time
try:
    import tomllib
except ModuleNotFoundError:
    try:
        import tomli as tomllib
    except ModuleNotFoundError:
        from setuptools._vendor import tomli as tomllib
from pathlib import Path
from typing import Any, Sequence

from project_metadata import studio_version, version


ROOT = Path(__file__).resolve().parents[1]
DELIVERY_ROOT = ROOT / "delivery"


def load_profile() -> dict[str, Any]:
    path = ROOT / "packaging/profiles/studio-gpu.toml"
    profile = tomllib.loads(path.read_text(encoding="utf-8"))
    if profile.get("id") != "studio-gpu":
        raise RuntimeError("invalid Studio delivery profile")
    if not profile.get("requires_tactile") or not profile.get("requires_gpu"):
        raise RuntimeError("Studio delivery must include the tactile GPU runtime")
    return profile


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def render(source: Path, destination: Path, *, executable: bool = False) -> None:
    content = (
        source.read_text(encoding="utf-8")
        .replace("@STUDIO_VERSION@", studio_version())
        .replace("@SDK_VERSION@", version())
    )
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(content, encoding="utf-8")
    destination.chmod(0o755 if executable else 0o644)


def write_tactile_template(destination: Path) -> None:
    source = ROOT / "configs/examples/tactile_control.example.json"
    data = json.loads(source.read_text(encoding="utf-8"))
    for side, serial in (("left", "LEFT_SENSOR_SERIAL"), ("right", "RIGHT_SENSOR_SERIAL")):
        calibration = data[side]
        calibration["serial_number"] = serial
        calibration["validated"] = False
        calibration["force_bias_raw"] = [0.0, 0.0, 0.0]
        calibration["depth_zero_raw"] = None
        calibration.pop("calibration_method", None)
    destination.write_text(
        json.dumps(data, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def git_state() -> dict[str, Any]:
    def run(*arguments: str) -> str:
        result = subprocess.run(
            ("git", *arguments),
            cwd=ROOT,
            check=False,
            capture_output=True,
            text=True,
        )
        return result.stdout.strip() if result.returncode == 0 else "unknown"

    return {
        "commit": run("rev-parse", "HEAD"),
        "dirty": bool(run("status", "--porcelain")),
    }


def copy_api_docs(destination: Path) -> None:
    shutil.copytree(ROOT / "docs/api", destination)
    for path in destination.rglob("*"):
        if path.suffix not in {".html", ".js", ".md"}:
            continue
        content = path.read_text(encoding="utf-8")
        for previous in ("0.1.4", "0.1.5", "0.2.0", "0.2.1"):
            content = content.replace(previous, version())
        path.write_text(content, encoding="utf-8")


def write_manifest(
    stage: Path,
    studio_deb: Path,
    sdk_wheel: Path,
    profile: dict[str, Any],
) -> None:
    manifest = {
        "schema_version": 1,
        "product": "dm-tactile-studio",
        "studio_version": studio_version(),
        "sdk_version": version(),
        "profile": profile["id"],
        "capabilities": {
            "features": profile["features"],
            "required_calibrations": profile["required_calibrations"],
            "tactile": profile["requires_tactile"],
            "gpu": profile["requires_gpu"],
        },
        "runtime": {
            "environment": "dm_xense",
            "python": "3.10.12",
            "cuda": "12.9.0",
            "cudnn": "9.14.0.64",
            "xensesdk": "2.1.2",
        },
        "built_at_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "source": git_state(),
        "artifacts": {
            studio_deb.name: sha256(studio_deb),
            sdk_wheel.name: sha256(sdk_wheel),
        },
    }
    (stage / "build-manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def write_checksums(stage: Path) -> None:
    rows = []
    for path in sorted(item for item in stage.rglob("*") if item.is_file()):
        relative = path.relative_to(stage).as_posix()
        if path.name != "SHA256SUMS":
            rows.append(f"{sha256(path)}  {relative}")
    (stage / "SHA256SUMS").write_text("\n".join(rows) + "\n", encoding="utf-8")


def assemble() -> tuple[Path, Path, Path]:
    profile = load_profile()
    studio_release = studio_version()
    sdk_release = version()
    studio_deb = ROOT / "dist/studio" / f"dm-tactile-studio_{studio_release}_amd64.deb"
    sdk_wheel = (
        ROOT
        / "dist/sdk"
        / f"dm_gripper_sdk-{sdk_release}-cp310-cp310-linux_x86_64.whl"
    )
    missing = [str(path) for path in (studio_deb, sdk_wheel) if not path.is_file()]
    if missing:
        raise SystemExit("build the required artifacts first:\n  " + "\n  ".join(missing))

    delivery_name = f"{profile['delivery_prefix']}-{studio_release}"
    final_directory = DELIVERY_ROOT / delivery_name
    archive = DELIVERY_ROOT / f"{delivery_name}.tar.gz"
    archive_checksum = DELIVERY_ROOT / f"{archive.name}.sha256"
    DELIVERY_ROOT.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix=f".{delivery_name}-", dir=DELIVERY_ROOT) as temp:
        stage = Path(temp) / delivery_name
        for directory in ("packages", "requirements", "runtime", "configs", "licenses"):
            (stage / directory).mkdir(parents=True, exist_ok=True)

        render(ROOT / "packaging/README.studio.delivery.md", stage / "README.md")
        render(ROOT / "packaging/install.delivery.sh", stage / "install.sh", executable=True)
        render(
            ROOT / "packaging/uninstall.studio.delivery.sh",
            stage / "uninstall.sh",
            executable=True,
        )
        render(
            ROOT / "packaging/activate.delivery.sh",
            stage / "runtime/activate.sh",
            executable=True,
        )
        render(
            ROOT / "packaging/deactivate.delivery.sh",
            stage / "runtime/deactivate.sh",
            executable=True,
        )
        shutil.copy2(studio_deb, stage / "packages" / studio_deb.name)
        shutil.copy2(sdk_wheel, stage / "packages" / sdk_wheel.name)
        shutil.copy2(ROOT / "LICENSE", stage / "licenses/LICENSE")
        shutil.copy2(
            ROOT / "third_party/dm_device_sdk/NOTICE",
            stage / "licenses/DM_DEVICE_SDK_NOTICE",
        )
        for requirement in ("tactile-runtime.lock", "tactile-system.lock"):
            shutil.copy2(
                ROOT / "requirements" / requirement,
                stage / "requirements" / requirement,
            )
        write_tactile_template(stage / "configs/tactile_control.template.json")
        copy_api_docs(stage / "docs")
        write_manifest(stage, studio_deb, sdk_wheel, profile)
        write_checksums(stage)

        if final_directory.exists():
            shutil.rmtree(final_directory)
        shutil.move(str(stage), final_directory)

    archive.unlink(missing_ok=True)
    with tarfile.open(archive, "w:gz") as bundle:
        bundle.add(final_directory, arcname=delivery_name)
    archive_checksum.write_text(
        f"{sha256(archive)}  {archive.name}\n",
        encoding="utf-8",
    )
    return final_directory, archive, archive_checksum


def main(argv: Sequence[str] | None = None) -> int:
    if argv:
        raise SystemExit("assemble_studio_delivery.py does not accept arguments")
    directory, archive, checksum = assemble()
    print(f"Studio delivery directory: {directory}")
    print(f"Studio delivery archive:   {archive}")
    print(f"Archive checksum:          {checksum}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
