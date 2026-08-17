"""Versioned mechanical-calibration records for Studio and commissioning."""

from __future__ import annotations

import json
import os
import re
import tempfile
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping

from dm_gripper.core.kinematics import MechanismType
from dm_gripper.core.control_models import TactileSystemConfig

from .calibration import read_gripper_calibration


ACTIVE_MANIFEST_NAME = "active.json"


def default_mechanical_calibration_directory() -> Path:
    """Return the external user directory reserved for mechanical records."""

    config_home = Path(
        os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")
    ).expanduser()
    return (config_home / "dm-gripper" / "calibrations" / "mechanical").resolve()


def default_tactile_calibration_directory() -> Path:
    """Return the external user directory reserved for tactile records."""

    config_home = Path(
        os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")
    ).expanduser()
    return (config_home / "dm-gripper" / "calibrations" / "tactile").resolve()


@dataclass(frozen=True)
class MechanicalCalibrationRecord:
    """Identity and location of one immutable calibration result."""

    calibration_id: str
    created_at: str
    path: str
    mechanism: str
    can_id: int
    master_id: int
    adapter_serial: str | None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class MechanicalCalibrationArchive:
    """Allocate unique records and atomically select the active result."""

    def __init__(self, directory: str | os.PathLike[str] | None = None) -> None:
        selected = (
            default_mechanical_calibration_directory()
            if directory is None
            else Path(directory).expanduser().resolve()
        )
        self.directory = selected

    @property
    def manifest_path(self) -> Path:
        return self.directory / ACTIVE_MANIFEST_NAME

    def allocate_path(
        self,
        *,
        mechanism: MechanismType | str,
        can_id: int,
    ) -> tuple[Path, str, str]:
        """Prepare a writable directory and return a collision-resistant path."""

        selected_mechanism = MechanismType(mechanism)
        self.directory.mkdir(parents=True, exist_ok=True)
        # Fail before the gripper moves if the archive cannot be written.
        with tempfile.NamedTemporaryFile(dir=self.directory, prefix=".write-check-"):
            pass
        now = datetime.now(timezone.utc)
        created_at = now.isoformat(timespec="microseconds")
        timestamp = now.strftime("%Y%m%dT%H%M%S.%fZ")
        calibration_id = uuid.uuid4().hex
        mechanism_slug = selected_mechanism.value.replace("_", "-")
        filename = (
            f"{timestamp}__can-{int(can_id):03x}__{mechanism_slug}__"
            f"{calibration_id[:12]}.json"
        )
        path = self.directory / filename
        if path.exists():
            raise FileExistsError(f"calibration record already exists: {path}")
        return path, calibration_id, created_at

    def activate(
        self,
        record_path: str | os.PathLike[str],
        *,
        calibration_id: str,
        created_at: str,
        mechanism: MechanismType | str,
        can_id: int,
        master_id: int,
        adapter_serial: str | None,
    ) -> MechanicalCalibrationRecord:
        """Validate, annotate, and make a newly written record active."""

        path = Path(record_path).expanduser().resolve()
        if path.parent != self.directory:
            raise ValueError(f"calibration record must be inside {self.directory}")
        calibration = read_gripper_calibration(str(path))
        selected_mechanism = MechanismType(mechanism)
        if calibration.mechanism is not selected_mechanism:
            raise ValueError(
                f"record mechanism is {calibration.mechanism.value}, "
                f"expected {selected_mechanism.value}"
            )
        try:
            payload = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"invalid mechanical calibration record {path}: {exc}") from exc
        if not isinstance(payload, dict):
            raise ValueError(f"invalid mechanical calibration record {path}")

        record = MechanicalCalibrationRecord(
            calibration_id=calibration_id,
            created_at=created_at,
            path=str(path),
            mechanism=selected_mechanism.value,
            can_id=int(can_id),
            master_id=int(master_id),
            adapter_serial=adapter_serial,
        )
        payload["record"] = {
            key: value
            for key, value in record.to_dict().items()
            if key != "path"
        }
        self._atomic_write(path, payload)
        self._atomic_write(
            self.manifest_path,
            {
                "schema_version": 1,
                "active_file": path.name,
                "calibration_id": calibration_id,
                "updated_at": datetime.now(timezone.utc).isoformat(
                    timespec="microseconds"
                ),
            },
        )
        return record

    def resolve_active(self) -> Path | None:
        """Return the active record, or ``None`` before the first archive run."""

        if not self.manifest_path.is_file():
            return None
        try:
            manifest = json.loads(self.manifest_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(
                f"invalid mechanical calibration manifest {self.manifest_path}: {exc}"
            ) from exc
        if not isinstance(manifest, dict) or manifest.get("schema_version") != 1:
            raise ValueError(
                f"invalid mechanical calibration manifest {self.manifest_path}"
            )
        active_file = manifest.get("active_file")
        if not isinstance(active_file, str) or Path(active_file).name != active_file:
            raise ValueError(
                f"invalid active_file in mechanical calibration manifest "
                f"{self.manifest_path}"
            )
        path = (self.directory / active_file).resolve()
        if path.parent != self.directory or not path.is_file():
            raise FileNotFoundError(f"active mechanical calibration is missing: {path}")
        read_gripper_calibration(str(path))
        return path

    def describe_active(self) -> MechanicalCalibrationRecord | None:
        """Read record metadata for the Studio status surface."""

        path = self.resolve_active()
        if path is None:
            return None
        payload = json.loads(path.read_text(encoding="utf-8"))
        metadata = payload.get("record") if isinstance(payload, dict) else None
        if not isinstance(metadata, Mapping):
            return None
        try:
            return MechanicalCalibrationRecord(
                calibration_id=str(metadata["calibration_id"]),
                created_at=str(metadata["created_at"]),
                path=str(path),
                mechanism=str(metadata["mechanism"]),
                can_id=int(metadata["can_id"]),
                master_id=int(metadata["master_id"]),
                adapter_serial=(
                    None
                    if metadata.get("adapter_serial") is None
                    else str(metadata["adapter_serial"])
                ),
            )
        except (KeyError, TypeError, ValueError):
            return None

    @staticmethod
    def _atomic_write(path: Path, payload: Mapping[str, Any]) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.parent / f".{path.name}.{uuid.uuid4().hex}.tmp"
        try:
            temporary.write_text(
                json.dumps(dict(payload), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            os.replace(temporary, path)
        finally:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass


@dataclass(frozen=True)
class TactileCalibrationRecord:
    """Identity and location of one immutable dual-sensor result."""

    calibration_id: str
    created_at: str
    path: str
    left_serial: str
    right_serial: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class TactileCalibrationArchive:
    """Store complete tactile-control snapshots without replacing history."""

    def __init__(self, directory: str | os.PathLike[str] | None = None) -> None:
        self.directory = (
            default_tactile_calibration_directory()
            if directory is None
            else Path(directory).expanduser().resolve()
        )

    @property
    def manifest_path(self) -> Path:
        return self.directory / ACTIVE_MANIFEST_NAME

    def allocate_path(
        self,
        *,
        left_serial: str,
        right_serial: str,
    ) -> tuple[Path, str, str]:
        if not left_serial or not right_serial or left_serial == right_serial:
            raise ValueError("tactile calibration requires two distinct serial numbers")
        self.directory.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=self.directory, prefix=".write-check-"):
            pass
        now = datetime.now(timezone.utc)
        created_at = now.isoformat(timespec="microseconds")
        timestamp = now.strftime("%Y%m%dT%H%M%S.%fZ")
        calibration_id = uuid.uuid4().hex
        left_slug = self._serial_slug(left_serial)
        right_slug = self._serial_slug(right_serial)
        path = self.directory / (
            f"{timestamp}__{left_slug}-{right_slug}__{calibration_id[:12]}.json"
        )
        if path.exists():
            raise FileExistsError(f"tactile calibration record already exists: {path}")
        return path, calibration_id, created_at

    def activate(
        self,
        record_path: str | os.PathLike[str],
        *,
        calibration_id: str,
        created_at: str,
        left_serial: str,
        right_serial: str,
    ) -> TactileCalibrationRecord:
        path = Path(record_path).expanduser().resolve()
        if path.parent != self.directory:
            raise ValueError(f"tactile calibration record must be inside {self.directory}")
        config = TactileSystemConfig.load(path)
        config.require_validated()
        if config.left.serial_number != left_serial:
            raise ValueError("left sensor serial does not match tactile configuration")
        if config.right.serial_number != right_serial:
            raise ValueError("right sensor serial does not match tactile configuration")
        payload = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(payload, dict):
            raise ValueError(f"invalid tactile calibration record {path}")
        record = TactileCalibrationRecord(
            calibration_id=calibration_id,
            created_at=created_at,
            path=str(path),
            left_serial=left_serial,
            right_serial=right_serial,
        )
        payload["record"] = {
            key: value for key, value in record.to_dict().items() if key != "path"
        }
        MechanicalCalibrationArchive._atomic_write(path, payload)
        MechanicalCalibrationArchive._atomic_write(
            self.manifest_path,
            {
                "schema_version": 1,
                "active_file": path.name,
                "calibration_id": calibration_id,
                "updated_at": datetime.now(timezone.utc).isoformat(
                    timespec="microseconds"
                ),
            },
        )
        return record

    def resolve_active(self) -> Path | None:
        if not self.manifest_path.is_file():
            return None
        try:
            manifest = json.loads(self.manifest_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(
                f"invalid tactile calibration manifest {self.manifest_path}: {exc}"
            ) from exc
        if not isinstance(manifest, dict) or manifest.get("schema_version") != 1:
            raise ValueError(f"invalid tactile calibration manifest {self.manifest_path}")
        active_file = manifest.get("active_file")
        if not isinstance(active_file, str) or Path(active_file).name != active_file:
            raise ValueError(
                f"invalid active_file in tactile calibration manifest {self.manifest_path}"
            )
        path = (self.directory / active_file).resolve()
        if path.parent != self.directory or not path.is_file():
            raise FileNotFoundError(f"active tactile calibration is missing: {path}")
        config = TactileSystemConfig.load(path)
        config.require_validated()
        return path

    def describe_active(self) -> TactileCalibrationRecord | None:
        path = self.resolve_active()
        if path is None:
            return None
        payload = json.loads(path.read_text(encoding="utf-8"))
        metadata = payload.get("record") if isinstance(payload, dict) else None
        if not isinstance(metadata, Mapping):
            return None
        try:
            return TactileCalibrationRecord(
                calibration_id=str(metadata["calibration_id"]),
                created_at=str(metadata["created_at"]),
                path=str(path),
                left_serial=str(metadata["left_serial"]),
                right_serial=str(metadata["right_serial"]),
            )
        except (KeyError, TypeError, ValueError):
            return None

    @staticmethod
    def _serial_slug(serial: str) -> str:
        slug = re.sub(r"[^A-Za-z0-9._-]+", "-", serial).strip("-._")
        if not slug:
            raise ValueError("sensor serial number cannot form a safe filename")
        return slug[:64]


__all__ = [
    "ACTIVE_MANIFEST_NAME",
    "MechanicalCalibrationArchive",
    "MechanicalCalibrationRecord",
    "TactileCalibrationArchive",
    "TactileCalibrationRecord",
    "default_mechanical_calibration_directory",
    "default_tactile_calibration_directory",
]
