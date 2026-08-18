#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
studio_root="${project_root}/apps/tactile_studio"
python_bin="${PYTHON_BIN:-${project_root}/.venv/bin/python}"

if [[ ! -x "${python_bin}" ]]; then
    echo "Python interpreter not found: ${python_bin}" >&2
    exit 1
fi
if ! command -v npm >/dev/null 2>&1; then
    echo "npm was not found; install Node.js 22 LTS first." >&2
    exit 1
fi
if ! command -v cargo >/dev/null 2>&1; then
    echo "cargo was not found; install the Rust stable toolchain first." >&2
    exit 1
fi

node_major="$(node -p 'process.versions.node.split(".")[0]')"
node_minor="$(node -p 'process.versions.node.split(".")[1]')"
if ! (( (node_major == 20 && node_minor >= 19) || (node_major == 22 && node_minor >= 12) || node_major > 22 )); then
    echo "Studio requires Node.js 20.19+ or 22.12+; found $(node --version)." >&2
    exit 1
fi

cd "${studio_root}"
if [[ ! -x node_modules/.bin/tauri ]]; then
    npm ci
fi
npm run tauri -- build --no-bundle

cd "${project_root}"
"${python_bin}" packaging/build_studio_deb.py

echo
echo "Studio package created in ${project_root}/dist/studio"
