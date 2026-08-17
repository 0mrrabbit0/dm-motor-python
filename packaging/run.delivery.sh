#!/usr/bin/env bash
set -euo pipefail

environment_name="${DM_GRIPPER_ENV:-dm_xense}"
delivery_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
calibration_path="${DM_GRIPPER_CALIBRATION:-${delivery_root}/configs/gripper_calibration.json}"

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

if [[ "$#" -eq 0 ]]; then
    echo "Usage: ./run.sh <python-script> [arguments ...]" >&2
    echo "Example: ./run.sh examples/07_direct_tactile_force_grasp.py --config configs/tactile_control.json --force 0.30" >&2
    exit 2
fi

if [[ ! -f "${calibration_path}" ]]; then
    echo "Gripper calibration not found: ${calibration_path}" >&2
    echo "Set DM_GRIPPER_CALIBRATION to this motor's gripper_calibration.json." >&2
    exit 1
fi

if ! conda_bin="$(find_conda)"; then
    echo "Conda was not found. Run ./install.sh after installing Miniconda or Anaconda." >&2
    exit 1
fi

if ! environment_prefix="$("${conda_bin}" run --name "${environment_name}" python -c 'import sys; print(sys.prefix)' 2>/dev/null)"; then
    echo "Conda environment ${environment_name} does not exist. Run ./install.sh first." >&2
    exit 1
fi

runtime_library_path="${environment_prefix}/lib:${environment_prefix}/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
exec "${conda_bin}" run --no-capture-output --name "${environment_name}" \
    /usr/bin/env PYTHONNOUSERSITE=1 LD_LIBRARY_PATH="${runtime_library_path}" \
    DM_GRIPPER_CALIBRATION="${calibration_path}" \
    python "$@"
