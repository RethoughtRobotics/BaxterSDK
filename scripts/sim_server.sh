#!/bin/bash
# Run sim_fleet.sh on a server: many simulated robots at once on a machine with more cores and GPUs.
# Usage: scripts/sim_server.sh sync | run NAME EPISODES [sim_fleet.sh options] | eval NAME [sim_eval_hub.sh args]
#        | status NAME | fetch NAME
#   sync    copy this checkout's code (and RethoughtAI's) to the server and build the workspace there
#   run     start sim_fleet.sh there in tmux (session fleet_NAME); it records, exports, pushes, renders
#   eval    start sim_eval_hub.sh there in tmux (session eval_NAME): scores Hub models as they are pushed
#   status  the run's progress (a run's or an eval's)
#   fetch   copy the run's fleet video and logs (an eval's results) back to DATA_DIR/fleet/NAME
# The server is set in scripts/server.conf (not tracked: it names a machine), written on first use:
#   SERVER=user@host    ssh destination
#   SERVER_DIR=...      the directory holding baxter_sdk and rethought_ai there
#   SERVER_DATA=...     DATA_DIR there: sessions, datasets, videos
# The server needs Docker with the NVIDIA runtime and the sim image (docker build -t baxter-sim:latest docker/sim).

if [[ " $* " =~ \ (-h|--help)\  || $# -eq 0 ]]; then sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0; fi
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF="${SCRIPT_DIR}/server.conf"
if [[ ! -f "$CONF" ]]; then
    cat > "$CONF" <<'CONF'
# The data generation server for scripts/sim_server.sh (not tracked by git)
SERVER=user@host
SERVER_DIR='~/FinalProject'
SERVER_DATA='~/FinalProject/data'
CONF
    echo "Wrote ${CONF}: enter the server there, then rerun." >&2
    exit 1
fi
# shellcheck source=/dev/null  # written on first use, not tracked
source "$CONF"
[[ "$SERVER" != user@host ]] || { echo "Enter the server in ${CONF}." >&2; exit 1; }
WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
FP_DIR="$(realpath "${WS_DIR}/..")"
on_server() { ssh -o BatchMode=yes "$SERVER" "$@"; }

case "$1" in
    sync)
        # Code only, nothing deleted there; the server's own outputs and environments stay
        for d in baxter_sdk/scripts baxter_sdk/src baxter_sdk/docker rethought_ai/src rethought_ai/configs; do
            rsync -rc --exclude .git --exclude build --exclude install --exclude log --exclude '.venv*' \
                --exclude __pycache__ --exclude '*.pyc' --exclude '*.egg-info' --exclude server.conf \
                "${FP_DIR}/${d}/" "${SERVER}:${SERVER_DIR}/${d}/"
        done
        # A Kilted-only shell (no other distro chained); the ZED driver needs its SDK, which a server lacks
        on_server "cd ${SERVER_DIR}/baxter_sdk && env -i HOME=\$HOME PATH=/usr/bin:/bin bash -c \
            'source /opt/ros/kilted/setup.bash && colcon build --packages-skip zed_components zed_wrapper zed_ros2 2>&1 | tail -3'"
        ;;
    run)
        NAME="$2"
        shift
        # ssh runs a non-login shell: uv (in ~/.local/bin) is not on its PATH
        on_server "mkdir -p ${SERVER_DATA}/fleet/${NAME} && tmux new-session -d -s fleet_${NAME} \
            'PATH=\$HOME/.local/bin:\$PATH DATA_DIR=${SERVER_DATA} bash ${SERVER_DIR}/baxter_sdk/scripts/sim_fleet.sh $* \
            > ${SERVER_DATA}/fleet/${NAME}/fleet_run.log 2>&1'"
        echo "started fleet_${NAME} on ${SERVER}; scripts/sim_server.sh status ${NAME}"
        ;;
    eval)
        NAME="$2"
        shift 2
        on_server "mkdir -p ${SERVER_DATA}/fleet/${NAME} && tmux new-session -d -s eval_${NAME} \
            'PATH=\$HOME/.local/bin:\$PATH bash ${SERVER_DIR}/baxter_sdk/scripts/sim_eval_hub.sh ${SERVER_DATA}/fleet/${NAME} $* \
            > ${SERVER_DATA}/fleet/${NAME}/fleet_run.log 2>&1'"
        echo "started eval_${NAME} on ${SERVER}; scripts/sim_server.sh status ${NAME}"
        ;;
    status)
        on_server "tail -n 15 ${SERVER_DATA}/fleet/$2/fleet_run.log; tail -qn 1 ${SERVER_DATA}/fleet/$2/robot_*/generate.log 2>/dev/null || true"
        ;;
    fetch)
        mkdir -p "${FP_DIR}/data/fleet/$2"
        rsync -r --exclude 'models/' --exclude 'logs/' --include '*.mp4' --include '*.log' --include '*.jsonl' \
            --include '*.txt' --include '*/' --exclude '*' \
            "${SERVER}:${SERVER_DATA}/fleet/$2/" "${FP_DIR}/data/fleet/$2/"
        echo "${FP_DIR}/data/fleet/$2"
        ;;
    *) echo "unknown command $1 (sync, run, eval, status, fetch)" >&2; exit 1 ;;
esac
