#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

echo "==================================================================="
echo "  Autonomous Warehouse AGV - Interactive Container Terminal"
echo "==================================================================="

# Grant local container access to host X server
xhost +local:root >/dev/null 2>&1 || true
xhost +local:agv >/dev/null 2>&1 || true

cd "${ROOT_DIR}/docker"

# If arguments are passed, execute them; otherwise open interactive bash shell
if [ $# -gt 0 ]; then
    docker compose run --rm agv_dev "$@"
else
    docker compose run --rm agv_dev /bin/bash
fi
