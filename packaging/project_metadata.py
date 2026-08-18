"""Read canonical release metadata without importing the SDK."""

from __future__ import annotations

import json
import re
try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 build hosts
    try:
        import tomli as tomllib
    except ModuleNotFoundError:
        from setuptools._vendor import tomli as tomllib
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def version() -> str:
    text = (ROOT / "src/dm_gripper/_version.py").read_text(encoding="utf-8")
    match = re.search(r'^__version__\s*=\s*["\']([^"\']+)["\']', text, re.MULTILINE)
    if match is None:
        raise RuntimeError("dm_gripper._version.__version__ was not found")
    return match.group(1)


def studio_version() -> str:
    data = json.loads(
        (ROOT / "apps/tactile_studio/src-tauri/tauri.conf.json").read_text(
            encoding="utf-8"
        )
    )
    return str(data["version"])


def project() -> dict:
    data = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    return data["project"]
