"""Assemble deterministic delivery profiles from one canonical SDK artifact."""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import tarfile
import tempfile
import time
try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 build hosts
    try:
        import tomli as tomllib
    except ModuleNotFoundError:
        from setuptools._vendor import tomli as tomllib
from pathlib import Path
from typing import Any, Sequence

from project_metadata import version


ROOT = Path(__file__).resolve().parents[1]
DELIVERY_ROOT = ROOT / "delivery"
DIST_ROOT = ROOT / "dist/sdk"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_profile(name: str) -> dict[str, Any]:
    path = ROOT / "packaging/profiles" / f"{name}.toml"
    if not path.is_file():
        raise SystemExit(f"unknown delivery profile: {name}")
    profile = tomllib.loads(path.read_text(encoding="utf-8"))
    required_fields = {
        "id",
        "delivery_suffix",
        "features",
        "required_calibrations",
        "requires_tactile",
        "requires_gpu",
    }
    missing = sorted(required_fields.difference(profile))
    if missing:
        raise SystemExit(
            f"invalid delivery profile {name}: missing {', '.join(missing)}"
        )
    if profile["requires_tactile"] != ("tactile" in profile["required_calibrations"]):
        raise SystemExit(
            f"invalid delivery profile {name}: tactile capability and calibration disagree"
        )
    if profile["requires_gpu"] and not profile["requires_tactile"]:
        raise SystemExit(
            f"invalid delivery profile {name}: GPU runtime requires the tactile variant"
        )
    return profile


def required_artifacts(release_version: str) -> tuple[Path, Path]:
    wheel = DIST_ROOT / (
        f"dm_gripper_sdk-{release_version}-cp310-cp310-linux_x86_64.whl"
    )
    deb = DIST_ROOT / f"dm-gripper-sdk_{release_version}_amd64.deb"
    missing = [str(path) for path in (wheel, deb) if not path.is_file()]
    if missing:
        raise SystemExit(
            "build the canonical SDK artifacts before assembling a profile:\n  "
            + "\n  ".join(missing)
        )
    return wheel, deb


def _write_tactile_template(source: Path, destination: Path) -> None:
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


def _copy_docs(source: Path, destination: Path, release_version: str) -> None:
    shutil.copytree(source, destination)
    for path in destination.rglob("*"):
        if path.suffix not in {".html", ".js", ".md"}:
            continue
        text = path.read_text(encoding="utf-8")
        for old in ("0.1.4", "0.1.5", "0.2.0", "0.2.1"):
            text = text.replace(old, release_version)
        path.write_text(text, encoding="utf-8")


def _copy_rendered(source: Path, destination: Path, release_version: str) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    text = source.read_text(encoding="utf-8")
    text = text.replace("@SDK_VERSION@", release_version)
    for old in ("0.1.4", "0.1.5", "0.2.0", "0.2.1"):
        text = text.replace(old, release_version)
    destination.write_text(text, encoding="utf-8")
    destination.chmod(source.stat().st_mode)


def _git_state() -> dict[str, Any]:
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


def _write_manifest(
    stage: Path,
    *,
    profile: dict[str, Any],
    release_version: str,
    wheel: Path,
    deb: Path,
    source_state: dict[str, Any],
) -> None:
    manifest = {
        "schema_version": 1,
        "sdk_version": release_version,
        "profile": profile["id"],
        "capabilities": {
            "features": profile["features"],
            "required_calibrations": profile["required_calibrations"],
            "tactile": profile["requires_tactile"],
            "gpu": profile["requires_gpu"],
        },
        "built_at_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "source": source_state,
        "artifacts": {
            wheel.name: sha256(wheel),
            deb.name: sha256(deb),
        },
    }
    (stage / "build-manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def _write_checksums(stage: Path) -> None:
    rows = []
    for path in sorted(item for item in stage.rglob("*") if item.is_file()):
        relative = path.relative_to(stage).as_posix()
        if path.name == "SHA256SUMS":
            continue
        rows.append(f"{sha256(path)}  {relative}")
    (stage / "SHA256SUMS").write_text("\n".join(rows) + "\n", encoding="utf-8")


def assemble(profile_name: str) -> tuple[Path, Path, Path]:
    profile = load_profile(profile_name)
    if profile.get("id") == "studio":
        raise SystemExit("the studio profile is built by its Tauri pipeline")
    release_version = version()
    wheel, deb = required_artifacts(release_version)
    delivery_name = f"dm-gripper-sdk-{release_version}{profile['delivery_suffix']}"
    final_dir = DELIVERY_ROOT / delivery_name
    archive = DELIVERY_ROOT / f"{delivery_name}.tar.gz"
    archive_hash = DELIVERY_ROOT / f"{archive.name}.sha256"
    DELIVERY_ROOT.mkdir(parents=True, exist_ok=True)
    source_state = _git_state()

    with tempfile.TemporaryDirectory(prefix=f".{delivery_name}-", dir=DELIVERY_ROOT) as temp:
        stage = Path(temp) / delivery_name
        directories = ["packages", "examples"]
        if profile.get("include_config_directory"):
            directories.append("configs")
        if profile.get("requirements"):
            directories.append("requirements")
        for directory in directories:
            (stage / directory).mkdir(parents=True, exist_ok=True)

        _copy_rendered(
            ROOT / profile["readme"],
            stage / "README.md",
            release_version,
        )
        if profile.get("changelog"):
            _copy_rendered(
                ROOT / profile["changelog"],
                stage / "CHANGELOG.md",
                release_version,
            )
        shutil.copy2(wheel, stage / "packages" / wheel.name)
        shutil.copy2(deb, stage / "packages" / deb.name)
        if profile.get("include_tactile_template"):
            tactile = ROOT / "configs/examples/tactile_control.example.json"
            _write_tactile_template(
                tactile,
                stage / "configs/tactile_control.template.json",
            )

        for requirement in profile.get("requirements", []):
            source = ROOT / requirement
            shutil.copy2(source, stage / "requirements" / source.name)
        for script in profile.get("scripts", []):
            target = stage / script["name"]
            _copy_rendered(ROOT / script["source"], target, release_version)
            target.chmod(0o755)
        for example in profile.get("examples", []):
            target = stage / "examples" / example["name"]
            shutil.copy2(ROOT / example["source"], target)
            target.chmod(0o755)

        docs = profile.get("docs")
        if docs:
            _copy_docs(ROOT / docs, stage / "docs", release_version)
        _write_manifest(
            stage,
            profile=profile,
            release_version=release_version,
            wheel=wheel,
            deb=deb,
            source_state=source_state,
        )
        _write_checksums(stage)

        if final_dir.exists():
            shutil.rmtree(final_dir)
        shutil.move(str(stage), final_dir)

    archive.unlink(missing_ok=True)
    with tarfile.open(archive, "w:gz") as bundle:
        bundle.add(final_dir, arcname=delivery_name)
    archive_hash.write_text(
        f"{sha256(archive)}  {archive.name}\n",
        encoding="utf-8",
    )
    return final_dir, archive, archive_hash


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--profile",
        choices=("basic", "tactile-gpu"),
        required=True,
    )
    args = parser.parse_args(argv)
    final_dir, archive, archive_hash = assemble(args.profile)
    print(f"Delivery directory: {final_dir}")
    print(f"Delivery archive:   {archive}")
    print(f"Archive checksum:   {archive_hash}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
