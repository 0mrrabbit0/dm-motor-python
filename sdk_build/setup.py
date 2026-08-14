"""Build the redistributable, binary-only DM gripper Python SDK wheel."""

from __future__ import annotations

import os
import platform
import shutil
from pathlib import Path

from Cython.Build import cythonize
from setuptools import Extension, find_packages, setup
from setuptools.command.build_py import build_py as _build_py
from setuptools.dist import Distribution as _Distribution


ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
(ROOT / "build" / "sdk_wheel" / "egg-info").mkdir(parents=True, exist_ok=True)

SDK_VERSION = "0.2.0"
COMPILED_MODULES = {
    "dm_motor.sdk",
    "dm_motor.gripper",
    "dm_motor.lugre",
    "dm_gripper.gripper",
    "dm_tactile.controller",
    "dm_tactile.direct_force",
    "dm_tactile.control_models",
    "dm_tactile.errors",
    "dm_tactile.grasp_service",
    "dm_tactile.mock",
    "dm_tactile.models",
    "dm_tactile.perception",
    "dm_tactile.recording",
    "dm_tactile.source",
    "dm_tactile.synchronization",
    "dm_tactile.validation",
    "dm_tactile.visualization",
    "dm_tactile.xense_adapter",
}


class BinaryBuildPy(_build_py):
    """Exclude compiled Python sources and bundle the vendor USB extension."""

    def find_package_modules(self, package, package_dir):
        modules = super().find_package_modules(package, package_dir)
        return [
            item
            for item in modules
            if f"{item[0]}.{item[1]}" not in COMPILED_MODULES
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

        source_dir = ROOT / "vendor" / "dm_device_sdk" / "linux" / arch
        drivers = sorted(source_dir.glob("usb_class*.so"))
        if len(drivers) != 1:
            raise RuntimeError(
                f"Expected one usb_class extension in {source_dir}, found {len(drivers)}"
            )

        target_dir = Path(self.build_lib) / "dm_motor" / "_vendor" / arch
        target_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(drivers[0], target_dir / drivers[0].name)


class BinarySdkDistribution(_Distribution):
    """Keep delivery metadata independent from the source project's metadata."""

    def _get_project_config_files(self, filenames):
        inifiles, _tomlfiles = super()._get_project_config_files(filenames)
        return inifiles, []


extensions = [
    Extension(module, [f"src/{module.replace('.', '/')}.py"])
    for module in sorted(COMPILED_MODULES)
]


setup(
    name="dm-gripper-sdk",
    version=SDK_VERSION,
    description="Binary Python SDK for a calibrated DM4310 robotic gripper",
    distclass=BinarySdkDistribution,
    packages=find_packages("src"),
    package_dir={"": "src"},
    package_data={"dm_gripper": ["*.json"]},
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
    cmdclass={"build_py": BinaryBuildPy},
    python_requires=">=3.10,<3.11",
    install_requires=["PyUSB>=1.2,<2"],
    extras_require={
        "tactile": [
            "numpy==2.2.4",
            "onnxruntime-gpu==1.20.0",
            "opencv-python==4.12.0.88",
            "xensesdk[onnx]==2.1.2",
        ],
    },
    include_package_data=False,
    zip_safe=False,
    options={
        "build": {"build_base": "build/sdk_wheel/build"},
        "egg_info": {"egg_base": "build/sdk_wheel/egg-info"},
        "bdist_wheel": {"bdist_dir": "build/sdk_wheel/bdist"},
    },
)
