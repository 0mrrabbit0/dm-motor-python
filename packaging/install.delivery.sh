#!/usr/bin/env bash
set -euo pipefail

delivery_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
environment_name="${DM_GRIPPER_ENV:-dm_xense}"
wheel_path="${delivery_root}/packages/dm_gripper_sdk-@SDK_VERSION@-cp310-cp310-linux_x86_64.whl"
runtime_lock="${delivery_root}/requirements/tactile-runtime.lock"
activation_script="${delivery_root}/runtime/activate.sh"
deactivation_script="${delivery_root}/runtime/deactivate.sh"
pip_cache="${TMPDIR:-/tmp}/dm-gripper-sdk-pip-${UID}"
minimum_driver="580.159.03"
studio_package=""

find_conda() {
    local candidate
    if [[ -n "${CONDA_EXE:-}" && -x "${CONDA_EXE}" ]]; then
        printf '%s\n' "${CONDA_EXE}"
        return 0
    fi
    if command -v conda >/dev/null 2>&1; then
        command -v conda
        return 0
    fi
    for candidate in \
        "${HOME}/miniconda3/bin/conda" \
        "${HOME}/anaconda3/bin/conda" \
        "/opt/conda/bin/conda"; do
        if [[ -x "${candidate}" ]]; then
            printf '%s\n' "${candidate}"
            return 0
        fi
    done
    return 1
}

if [[ "$(id -u)" == "0" ]]; then
    echo "Do not run this installer with sudo or as root." >&2
    echo "Run it as the Linux user that will operate the gripper." >&2
    exit 1
fi

if [[ ! "${environment_name}" =~ ^[A-Za-z0-9_.-]+$ ]]; then
    echo "Invalid Conda environment name: ${environment_name}" >&2
    exit 1
fi

if [[ "$(uname -m)" != "x86_64" ]]; then
    echo "DM Gripper SDK @SDK_VERSION@ supports only Linux x86_64." >&2
    exit 1
fi

if [[ ! -f "${wheel_path}" || ! -f "${runtime_lock}" ]]; then
    echo "The delivery package is incomplete; wheel or runtime lock is missing." >&2
    exit 1
fi

if [[ ! -f "${activation_script}" || ! -f "${deactivation_script}" ]]; then
    echo "The delivery package is incomplete; Conda activation scripts are missing." >&2
    exit 1
fi

studio_packages=("${delivery_root}"/packages/dm-tactile-studio_*_amd64.deb)
if [[ -e "${studio_packages[0]}" ]]; then
    if [[ "${#studio_packages[@]}" -ne 1 ]]; then
        echo "The delivery package must contain exactly one Studio Debian package." >&2
        exit 1
    fi
    studio_package="${studio_packages[0]}"
fi

if ! conda_bin="$(find_conda)"; then
    echo "Conda was not found." >&2
    echo "Install Miniconda or Anaconda, then run ./install.sh again." >&2
    exit 1
fi

if ! command -v nvidia-smi >/dev/null 2>&1; then
    echo "nvidia-smi is missing. An NVIDIA GPU and driver are required." >&2
    exit 1
fi

if ! driver_inventory="$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>&1)"; then
    echo "nvidia-smi cannot communicate with the NVIDIA driver:" >&2
    echo "${driver_inventory}" >&2
    exit 1
fi
driver_version="$(printf '%s\n' "${driver_inventory}" | head -n 1 | tr -d '[:space:]')"
if [[ -z "${driver_version}" ]] || ! dpkg --compare-versions "${driver_version}" ge "${minimum_driver}"; then
    echo "NVIDIA driver ${minimum_driver} or newer is required; found ${driver_version:-unknown}." >&2
    exit 1
fi

if ! gpu_inventory="$(nvidia-smi --query-gpu=name,memory.total --format=csv,noheader,nounits 2>&1)"; then
    echo "Failed to query NVIDIA GPU memory:" >&2
    echo "${gpu_inventory}" >&2
    exit 1
fi
if ! /usr/bin/python3 - "${gpu_inventory}" <<'PY'
import sys

rows = [row.strip() for row in sys.argv[1].splitlines() if row.strip()]
for row in rows:
    try:
        _name, memory_mib = row.rsplit(",", 1)
        if int(memory_mib.strip()) >= 8192:
            raise SystemExit(0)
    except ValueError:
        pass
raise SystemExit(1)
PY
then
    echo "At least one NVIDIA GPU with 8 GiB VRAM is required." >&2
    echo "Detected: ${gpu_inventory:-none}" >&2
    exit 1
fi

/usr/bin/python3 -c 'import ctypes.util, sys; sys.exit(0 if ctypes.util.find_library("usb-1.0") else 1)' || {
    echo "libusb-1.0 is missing. Install it with: sudo apt install libusb-1.0-0" >&2
    exit 1
}

conda_channels=(
    --override-channels
    --channel nvidia/label/cuda-12.9.0
    --channel nvidia
    --channel defaults
)
conda_specs=(
    python=3.10.12
    pip
    cuda-toolkit=12.9.0
    cudnn=9.14.0.64
)

if "${conda_bin}" env list | awk -v target="${environment_name}" '$1 == target { found=1 } END { exit !found }'; then
    echo "Updating Conda environment ${environment_name} ..."
    "${conda_bin}" install --yes --name "${environment_name}" \
        "${conda_channels[@]}" "${conda_specs[@]}"
else
    echo "Creating Conda environment ${environment_name} ..."
    "${conda_bin}" create --yes --name "${environment_name}" \
        "${conda_channels[@]}" "${conda_specs[@]}"
fi

environment_prefix="$("${conda_bin}" run --name "${environment_name}" python -c 'import sys; print(sys.prefix)')"
runtime_library_path="${environment_prefix}/lib:${environment_prefix}/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"

run_python() {
    "${conda_bin}" run --no-capture-output --name "${environment_name}" \
        /usr/bin/env PYTHONNOUSERSITE=1 LD_LIBRARY_PATH="${runtime_library_path}" \
        python "$@"
}

mkdir -p "${pip_cache}"
export PIP_CACHE_DIR="${pip_cache}"

echo "Installing the locked Xense GPU runtime into ${environment_name} ..."
run_python -m pip install --upgrade --require-hashes -r "${runtime_lock}"

echo "Installing DM Gripper SDK @SDK_VERSION@ into ${environment_name} ..."
run_python -m pip install --force-reinstall --no-deps "${wheel_path}"

install -Dm644 "${activation_script}" \
    "${environment_prefix}/etc/conda/activate.d/dm-gripper-sdk.sh"
install -Dm644 "${deactivation_script}" \
    "${environment_prefix}/etc/conda/deactivate.d/dm-gripper-sdk.sh"

echo "Checking installed dependency consistency ..."
run_python -m pip check

echo "Verifying the installed GPU runtime ..."
run_python - <<'PY'
import ctypes
import sys
from pathlib import Path

import cv2
import dm_gripper
import numpy
import onnxruntime
import usb
import xensesdk
from dm_gripper import (
    AdmittanceConfig,
    AdmittanceProfile,
    SlipControlConfig,
    TactileControlError,
)

prefix = Path(sys.prefix).resolve()
sdk_path = Path(dm_gripper.__file__).resolve()
if dm_gripper.__version__ != "@SDK_VERSION@":
    raise SystemExit(f"unexpected dm_gripper version: {dm_gripper.__version__}")
if prefix not in sdk_path.parents:
    raise SystemExit(f"dm_gripper was loaded outside the Conda environment: {sdk_path}")
if AdmittanceConfig.from_profile(AdmittanceProfile.DEFAULT).force_gain <= 0:
    raise SystemExit("admittance configuration API is unavailable")
if SlipControlConfig().target_multiplier < 1.0:
    raise SystemExit("slip-control configuration API is unavailable")

for library in (
    "libcuda.so.1",
    "libcudart.so.12",
    "libcublas.so.12",
    "libcublasLt.so.12",
    "libcufft.so.11",
    "libcurand.so.10",
    "libcudnn.so.9",
):
    ctypes.CDLL(library, mode=ctypes.RTLD_GLOBAL)

providers = onnxruntime.get_available_providers()
if "CUDAExecutionProvider" not in providers:
    raise SystemExit(f"ONNX Runtime CUDA provider is unavailable: {providers}")
capi = Path(onnxruntime.__file__).parent / "capi"
for name in ("libonnxruntime_providers_shared.so", "libonnxruntime_providers_cuda.so"):
    ctypes.CDLL(str(capi / name), mode=ctypes.RTLD_GLOBAL)

print(f"[OK] environment {prefix.name}")
print(f"[OK] Python {sys.version.split()[0]}")
print(f"[OK] dm-gripper-sdk {dm_gripper.__version__} from {sdk_path}")
print(f"[OK] xensesdk {getattr(xensesdk, '__version__', '2.1.2')}")
print(f"[OK] numpy {numpy.__version__}")
print(f"[OK] opencv-python {cv2.__version__}")
print(f"[OK] ONNX Runtime providers: {providers}")
print(f"[OK] PyUSB {usb.__version__}")
print(f"[OK] TactileControlError: {TactileControlError.__module__}")
PY

"${conda_bin}" run --no-capture-output --name "${environment_name}" \
    /usr/bin/env LD_LIBRARY_PATH="${runtime_library_path}" \
    "${environment_prefix}/bin/nvcc" --version | grep "release 12.9"

if [[ -n "${studio_package}" ]]; then
    if ! command -v sudo >/dev/null 2>&1; then
        echo "sudo is required to install the Studio desktop package." >&2
        exit 1
    fi
    apt_stage="$(mktemp -d "${TMPDIR:-/tmp}/dm-tactile-studio-apt.XXXXXX")"
    trap 'rm -rf "${apt_stage}"' EXIT
    install -m 0644 "${studio_package}" "${apt_stage}/"
    echo "Installing the DM Tactile Studio desktop application ..."
    sudo apt install --yes "${apt_stage}/$(basename "${studio_package}")"
    [[ -x /usr/bin/dm-tactile-studio ]] || {
        echo "Studio launcher was not installed at /usr/bin/dm-tactile-studio." >&2
        exit 1
    }
    [[ -f /usr/lib/dm-tactile-studio/apps/tactile_studio/launch.py ]] || {
        echo "Studio Python sidecar is missing after package installation." >&2
        exit 1
    }
    run_python -c \
        'import sys; sys.path.insert(0, "/usr/lib/dm-tactile-studio"); from apps.tactile_studio.backend.dm_gripper_studio import StudioBackendConfig; print("[OK] Studio Python sidecar")'
    rm -rf "${apt_stage}"
    trap - EXIT
fi

echo
echo "Installation complete: Conda environment ${environment_name}"
if [[ -n "${studio_package}" ]]; then
    echo "Launch DM Tactile Studio from the application menu or run:"
    echo "  dm-tactile-studio"
else
    echo "Run without activation:"
    echo "  ./run.sh examples/07_direct_tactile_force_grasp.py --config configs/tactile_control.json --force 0.30 --timeout 30"
    echo "Or activate once:"
    echo "  conda activate ${environment_name}"
fi
