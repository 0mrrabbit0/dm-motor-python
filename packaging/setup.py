"""Build the redistributable, binary-only DM gripper Python SDK wheel."""

from __future__ import annotations

import os
import platform
import shutil
import subprocess
from pathlib import Path

from Cython.Build import cythonize
from setuptools import Extension, find_packages, setup
from setuptools.command.build_ext import build_ext as _build_ext
from setuptools.command.build_py import build_py as _build_py
from setuptools.dist import Distribution as _Distribution

from project_metadata import project, version


ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
(ROOT / "build" / "sdk_wheel" / "egg-info").mkdir(parents=True, exist_ok=True)

PROJECT = project()
SDK_VERSION = version()
COMPILED_MODULES = {
    "dm_gripper.adapters.dm_motor.controller",
    "dm_gripper.adapters.dm_motor.friction",
    "dm_gripper.adapters.dm_motor.sdk",
    "dm_gripper.adapters.config.gripper_calibration",
    "dm_gripper.adapters.tactile.mock",
    "dm_gripper.adapters.tactile.validation",
    "dm_gripper.adapters.xense.sensor",
    "dm_gripper.api.client",
    "dm_gripper.application.grasp_service",
    "dm_gripper.application.live_stream",
    "dm_gripper.application.recording",
    "dm_gripper.application.synchronization",
    "dm_gripper.cli.check_environment",
    "dm_gripper.domain.control.continuous",
    "dm_gripper.domain.control.direct_force",
    "dm_gripper.domain.control.perception",
    "dm_gripper.domain.control.position",
    "dm_gripper.domain.control_models",
    "dm_gripper.domain.errors",
    "dm_gripper.domain.identification.r0",
    "dm_gripper.domain.models",
    "dm_gripper.domain.tactile_models",
    "dm_gripper.ports.motor",
    "dm_gripper.ports.tactile",
    "dm_gripper.presentation.stream_payload",
    "dm_gripper.presentation.studio",
    "dm_gripper.presentation.visualization",
    "dm_gripper.runtime.composition",
    "dm_gripper.runtime.maintenance",
    "dm_gripper.runtime.r0_identification",
}

EXCLUDED_MODULES = {
    "dm_tactile.r0_identification",
    "dm_tactile.studio_diagnostics",
    "dm_tactile.studio_server",
}


class BinaryBuildPy(_build_py):
    """Exclude compiled Python sources and bundle the vendor USB extension."""

    def find_package_modules(self, package, package_dir):
        modules = super().find_package_modules(package, package_dir)
        return [
            item
            for item in modules
            if f"{item[0]}.{item[1]}" not in COMPILED_MODULES
            and f"{item[0]}.{item[1]}" not in EXCLUDED_MODULES
        ]

    def run(self):
        super().run()
        machine = platform.machine()
        arch_map = {"x86_64": "x86_64", "amd64": "x86_64"}
        arch = arch_map.get(machine.lower(), machine.lower())
        if arch != "x86_64":
            raise RuntimeError(
                "The bundled usb_class driver currently supports only Linux x86_64."
            )

        source_dir = ROOT / "third_party" / "dm_device_sdk" / "linux" / arch
        drivers = sorted(source_dir.glob("usb_class*.so"))
        if len(drivers) != 1:
            raise RuntimeError(
                f"Expected one usb_class extension in {source_dir}, found {len(drivers)}"
            )

        target_dir = (
            Path(self.build_lib)
            / "dm_gripper"
            / "adapters"
            / "dm_motor"
            / "_vendor"
            / arch
        )
        target_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(drivers[0], target_dir / drivers[0].name)


class BinarySdkDistribution(_Distribution):
    """Keep delivery metadata independent from the source project's metadata."""

    def _get_project_config_files(self, filenames):
        inifiles, _tomlfiles = super()._get_project_config_files(filenames)
        return inifiles, []


class PortableBuildExt(_build_ext):
    """Remove build-host RPATH entries from every delivered extension."""

    def run(self):
        super().run()
        patchelf = shutil.which("patchelf")
        if patchelf is None:
            raise RuntimeError("patchelf is required to build the portable SDK wheel")
        for library in sorted(Path(self.build_lib).rglob("*.so")):
            subprocess.run(
                [patchelf, "--remove-rpath", str(library)],
                check=True,
            )


extensions = [
    Extension(module, [f"src/{module.replace('.', '/')}.py"])
    for module in sorted(COMPILED_MODULES)
]


setup(
    name=PROJECT["name"],
    version=SDK_VERSION,
    description=PROJECT["description"],
    distclass=BinarySdkDistribution,
    packages=find_packages("src"),
    package_dir={"": "src"},
    # Motor/gripper calibration is deployment data, not SDK package data.
    # Applications select it with Gripper(calib_path=...) or the
    # DM_GRIPPER_CALIBRATION environment variable.
    package_data={},
    ext_modules=cythonize(
        extensions,
        compiler_directives={
            "language_level": "3",
            "embedsignature": True,
            "binding": True,
        },
        build_dir="build/sdk_cython",
        annotate=False,
    ),
    cmdclass={"build_py": BinaryBuildPy, "build_ext": PortableBuildExt},
    python_requires=PROJECT["requires-python"],
    install_requires=PROJECT["dependencies"],
    extras_require=PROJECT["optional-dependencies"],
    entry_points={
        "console_scripts": [
            f"{name}={target}" for name, target in PROJECT["scripts"].items()
        ]
    },
    include_package_data=False,
    zip_safe=False,
    options={
        "build": {"build_base": "build/sdk_wheel/build"},
        "egg_info": {"egg_base": "build/sdk_wheel/egg-info"},
        "bdist_wheel": {"bdist_dir": "build/sdk_wheel/bdist"},
    },
)
