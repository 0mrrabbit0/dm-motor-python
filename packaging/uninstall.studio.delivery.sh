#!/usr/bin/env bash
set -euo pipefail

environment_name="${DM_GRIPPER_ENV:-dm_xense}"

sudo apt remove dm-tactile-studio

echo
echo "DM Tactile Studio was removed."
echo "The shared Conda environment ${environment_name} and device calibrations were preserved."
echo "Remove them separately only when no SDK application still uses them."
