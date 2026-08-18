#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python_bin="${PYTHON_BIN:-${project_root}/.venv/bin/python}"

if [[ ! -x "${python_bin}" ]]; then
    echo "Python interpreter not found: ${python_bin}" >&2
    exit 1
fi

python_version="$(${python_bin} -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
if [[ "${python_version}" != "3.10" ]]; then
    echo "SDK wheel must be built with CPython 3.10; found ${python_version}" >&2
    exit 1
fi

${python_bin} -c 'import Cython, wheel, sys; __import__("tomllib" if sys.version_info >= (3, 11) else "tomli")' 2>/dev/null || {
    echo "Missing build tools. Install them with:" >&2
    echo "  ${python_bin} -m pip install 'Cython>=3,<4' 'wheel>=0.40' 'tomli>=2,<3'" >&2
    exit 1
}

cd "${project_root}"
sdk_version="$(${python_bin} -c 'import sys; sys.path.insert(0, "src"); from dm_gripper._version import __version__; print(__version__)')"
wheel_path="dist/sdk/dm_gripper_sdk-${sdk_version}-cp310-cp310-linux_x86_64.whl"
rm -rf "${project_root}/build/sdk_wheel" "${project_root}/build/sdk_cython"
if [[ -e "${wheel_path}" ]]; then
    rm -f "${wheel_path}"
fi
${python_bin} packaging/setup.py bdist_wheel --dist-dir dist/sdk
if [[ ! -f "${wheel_path}" ]]; then
    echo "SDK build did not create the expected wheel: ${wheel_path}" >&2
    exit 1
fi
${python_bin} packaging/build_deb.py

echo
echo "SDK wheel and Debian package created in ${project_root}/dist/sdk"
