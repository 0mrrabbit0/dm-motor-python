#!/usr/bin/env bash
set -euo pipefail

environment_name="${DM_GRIPPER_ENV:-dm_xense}"
studio_root="/usr/lib/dm-tactile-studio"
studio_binary="${studio_root}/dm-tactile-studio-ui"
data_root="${XDG_DATA_HOME:-${HOME}/.local/share}/dm-tactile-studio"

fail() {
    local message="$1"
    if command -v notify-send >/dev/null 2>&1; then
        notify-send --urgency=critical "DM Tactile Studio" "${message}" || true
    fi
    printf 'DM Tactile Studio: %s\n' "${message}" >&2
    exit 1
}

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

[[ -x "${studio_binary}" ]] || fail "桌面程序不完整，请重新安装 dm-tactile-studio。"
[[ -f "${studio_root}/apps/tactile_studio/launch.py" ]] || \
    fail "Python sidecar 不完整，请重新安装 dm-tactile-studio。"

conda_bin="$(find_conda)" || \
    fail "未找到 Conda，请从 Studio 交付目录重新运行 ./install.sh。"

environment_prefix="$("${conda_bin}" run --name "${environment_name}" \
    python -c 'import sys; print(sys.prefix)' 2>/dev/null)" || \
    fail "Conda 环境 ${environment_name} 不存在，请从 Studio 交付目录重新运行 ./install.sh。"

python_bin="${environment_prefix}/bin/python"
[[ -x "${python_bin}" ]] || fail "环境 ${environment_name} 中缺少 Python。"

runtime_library_path="${environment_prefix}/lib:${environment_prefix}/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
mkdir -p "${data_root}"

export DM_TACTILE_STUDIO_ROOT="${studio_root}"
export DM_TACTILE_STUDIO_PYTHON="${python_bin}"
export DM_TACTILE_STUDIO_DATA_DIR="${data_root}"
export PYTHONNOUSERSITE=1
export LD_LIBRARY_PATH="${runtime_library_path}"
export PATH="${environment_prefix}/bin:${PATH}"
export CONDA_PREFIX="${environment_prefix}"
export CONDA_DEFAULT_ENV="${environment_name}"

exec "${studio_binary}" "$@"
