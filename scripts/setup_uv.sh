#!/usr/bin/env bash
# Bootstrap the unified uv Python environments for BaxterSDK without shadowing ROS apt numpy/Pinocchio.
# Usage: scripts/setup_uv.sh [--sim]
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

if ! command -v uv >/dev/null 2>&1; then
    echo "ERROR: uv is required (https://docs.astral.sh/uv/)" >&2
    exit 1
fi

SYS_PY="$(command -v python3)"
echo "Creating ROS-compatible .venv-ros using $SYS_PY (--system-site-packages)..."
uv venv --python "$SYS_PY" --system-site-packages --allow-existing .venv-ros
uv pip install --python .venv-ros/bin/python -r src/baxter_teleop/requirements.txt

if [[ "${1:-}" == --sim ]]; then
    echo "Syncing baxter_mujoco simulation environment..."
    (cd src/baxter_mujoco && uv sync --frozen --group ros --group dev)
fi

echo "Done. Python: ${WS_DIR}/.venv-ros/bin/python"
