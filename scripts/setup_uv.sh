#!/usr/bin/env bash
# Bootstrap the ROS-compatible .venv-ros Python environment for BaxterSDK across Jazzy, Kilted, and Lyrical.
# Always binds to /usr/bin/python3 (--system-site-packages) so ROS apt rclpy, numpy, and Pinocchio stay visible.
# Usage: scripts/setup_uv.sh [--sim]
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

# Locate uv even if the user just installed it and has not restarted their shell yet.
for _p in "$HOME/.local/bin" "$HOME/.cargo/bin"; do
    [[ -d "$_p" && ":$PATH:" != *":$_p:"* ]] && export PATH="$_p:$PATH"
done
unset _p

if ! command -v uv >/dev/null 2>&1; then
    echo "ERROR: uv is required. Install it with:" >&2
    echo "  curl -LsSf https://astral.sh/uv/install.sh | sh" >&2
    exit 1
fi

# Always use the distro's system python3, never an active conda/uv venv whose ABI won't match rclpy.
SYS_PY="/usr/bin/python3"
if [[ ! -x "$SYS_PY" ]]; then
    SYS_PY="$(command -v python3)"
fi
SYS_VER="$("$SYS_PY" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"

# Recreate .venv-ros if an existing venv was built for a different Python minor version (e.g. 24.04 vs 26.04).
if [[ -x ".venv-ros/bin/python" ]]; then
    VENV_VER="$(.venv-ros/bin/python -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")' 2>/dev/null || true)"
    if [[ "$VENV_VER" != "$SYS_VER" ]]; then
        echo "Recreating .venv-ros (was Python ${VENV_VER:-unknown}, system is Python ${SYS_VER})..."
        rm -rf .venv-ros
    fi
fi

echo "Creating ROS-compatible .venv-ros using $SYS_PY (Python $SYS_VER, --system-site-packages)..."
uv venv --python "$SYS_PY" --system-site-packages --allow-existing .venv-ros
uv pip install --python .venv-ros/bin/python -r src/baxter_teleop/requirements.txt

if [[ "${1:-}" == --sim ]]; then
    echo "Syncing baxter_mujoco simulation environment..."
    (cd src/baxter_mujoco && uv sync --frozen --group ros --group dev)
fi

.venv-ros/bin/python -c "import numpy, scipy, ruckig; print('Verified .venv-ros: numpy, scipy, ruckig OK')"
echo "Done. Python: ${WS_DIR}/.venv-ros/bin/python"
