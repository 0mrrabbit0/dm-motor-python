#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
python_bin="${PYTHON_BIN:-python3}"

cd "${project_root}"
export PYTHONPATH="${project_root}/src${PYTHONPATH:+:${PYTHONPATH}}"

"${python_bin}" -m pytest -q
"${python_bin}" -m compileall -q \
    src scripts examples packaging apps/tactile_studio/backend

if "${python_bin}" -c 'import ruff' >/dev/null 2>&1; then
    "${python_bin}" -m ruff check \
        src tests scripts examples packaging apps/tactile_studio/backend
fi
