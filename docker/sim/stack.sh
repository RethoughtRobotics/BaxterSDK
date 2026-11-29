#!/usr/bin/env bash
# Inside the sim image (docker/sim/eval.sh starts it): build what this checkout is missing, start the
# headless stack as scripts/run_sim_teleop.sh --cup --cameras --left --policy-target does, run one
# closed-loop evaluation, record scripted demonstrations or collect corrections, and stop.
#   stack.sh MODEL [evaluator args...]     e.g. stack.sh /path/ckpt --cup-color red --seeds 1000-1004 --out x.jsonl
#   stack.sh --datagen NAME EPISODES SEED OUT [generator args...]   e.g. ... --region id
#   stack.sh --correct MODEL NAME OUT [corrector args...]   the policy runs, the expert takes over (datagen.correct)
#   stack.sh --finish NAME SESSION OUT PUSH [fleet logs...]   export SESSION as NAME, push if PUSH, render the logs
# --correct records session NAME as --datagen does. --finish with CORRECTIONS=1 exports a session of
# correction rollouts as the robot's are: adapt corrections --whole, then adapt lerobot --intervention;
# EXPORT_ARGS adds adapt lerobot flags (--speed-to 89: a warped export).
# ADAPTER (a nudge adapter directory) runs the policy with it at alpha 1. --datagen records session NAME
# under OUT/sessions (the RethoughtAI recorder, as on the robot) and logs the sim state to OUT/fleet.npz
# (baxter_mujoco.fleet).
# The container has its own network, so its Zenoh router and ROS domain are its own.
set -eo pipefail
WS="$(realpath "$(dirname "${BASH_SOURCE[0]}")/../..")"  # this BaxterSDK checkout
RAI="$(realpath -m "${WS}/../rethought_ai")"
MODEL="$1"
shift
LOG="${LOG_DIR:-/tmp}/sim_stack"
mkdir -p "$LOG"

set +u
source /opt/ros/kilted/setup.bash
set -u
if [[ ! -f "${WS}/install/setup.bash" ]]; then
    (cd "$WS" && colcon build --packages-up-to baxter_teleop baxter_tools baxter_description > "${LOG}/colcon.log" 2>&1)
fi
if [[ ! -x "${WS}/.venv-ros/bin/python" ]]; then  # src/baxter_teleop/requirements.txt: ruckig only
    python3.12 -m venv --system-site-packages "${WS}/.venv-ros"
    "${WS}/.venv-ros/bin/pip" install -q -r "${WS}/src/baxter_teleop/requirements.txt"
fi
(cd "${WS}/src/baxter_mujoco" && uv sync -q --group ros)
source "${WS}/scripts/env.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-43}"
if [[ "$MODEL" == --finish ]]; then  # no sim: the export (it reads the bags through ROS), push and fleet video
    NAME="$1" SESSION="$2" OUT="$3" PUSH="$4"
    shift 4
    FLAGS=()
    if [[ "${CORRECTIONS:-}" == 1 ]]; then
        mapfile -t bags < <(find "$SESSION" -mindepth 1 -maxdepth 1 -name 'episode_*' | sort -V)
        (cd "$RAI" && .venv/bin/adapt corrections "${bags[@]}" --whole --out "${OUT}/corrections/${NAME}")
        SESSION="${OUT}/corrections/${NAME}" FLAGS=(--intervention)
    fi
    read -ra extra <<< "${EXPORT_ARGS:-}"  # more adapt lerobot flags, e.g. --speed-to 89 for a warped export
    FLAGS+=("${extra[@]}")
    (cd "$RAI" && .venv/bin/adapt lerobot "$SESSION" --repo-id "andnetdeboer/${NAME}" "${FLAGS[@]}" \
        --task 'Pick up the blue cup and place it in the red container' --labels measured --lead 0 --output "${OUT}/dataset")
    [[ "$PUSH" != 1 ]] || (cd "$RAI" && .venv/bin/adapt push "${OUT}/dataset" --repo-id "andnetdeboer/${NAME}" --public)
    cd "${WS}/src/baxter_mujoco"
    exec uv run python -m baxter_mujoco.fleet render "${OUT}/fleet.mp4" "$@"
fi
if [[ -n "${ZENOH_PORT:-}" ]]; then  # a shared network (Apptainer on a cluster node): a router of our own
    cfg=/opt/ros/kilted/share/rmw_zenoh_cpp/config
    sed "s|\"tcp/\[::\]:7447\"|\"tcp/127.0.0.1:${ZENOH_PORT}\"|" "${cfg}/DEFAULT_RMW_ZENOH_ROUTER_CONFIG.json5" > "${LOG}/router.json5"
    sed "s|\"tcp/localhost:7447\"|\"tcp/127.0.0.1:${ZENOH_PORT}\"|" "${cfg}/DEFAULT_RMW_ZENOH_SESSION_CONFIG.json5" > "${LOG}/session.json5"
    if ! grep -q "127.0.0.1:${ZENOH_PORT}" "${LOG}/router.json5" || ! grep -q "127.0.0.1:${ZENOH_PORT}" "${LOG}/session.json5"; then
        echo "could not set the Zenoh port in ${LOG}" >&2
        exit 2
    fi
    export ZENOH_ROUTER_CONFIG_URI="${LOG}/router.json5" ZENOH_SESSION_CONFIG_URI="${LOG}/session.json5"
fi

pids=()
stop_all() {  # each started command's whole process group
    local p
    for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
}
trap stop_all EXIT
start() {  # $1 log name, then the command, in its own process group
    local name="$1"
    shift
    setsid "$@" > "${LOG}/${name}.log" 2>&1 &
    pids+=($!)
}
wait_for_topic() {
    local deadline=$((SECONDS + $2))
    while ((SECONDS < deadline)); do
        timeout -k 2 5 ros2 topic echo --once "$1" > /dev/null 2>&1 && return 0
        sleep 0.5
    done
    echo "no $1 within $2 s (logs: ${LOG})" >&2
    return 1
}

# Our own router on our own port: launch_sim.sh only starts one when none runs, and on a shared node
# another job's would count
[[ -z "${ZENOH_PORT:-}" ]] || start router ros2 run rmw_zenoh_cpp rmw_zenohd
start sim "${SIM_DIR}/launch_sim.sh" --ros --scene cup --no-viewer --cameras
wait_for_topic /robot/joint_states 120
ros2 run baxter_tools tuck_arms -u > "${LOG}/tuck.log" 2>&1
# --correct: the teleop follows what datagen.correct forwards (the runtime's targets, or the expert's)
TARGETS=/policy
[[ "$MODEL" == --correct ]] && TARGETS=/correct
start teleop "${WS}/.venv-ros/bin/python" -m baxter_teleop --input vr --arm left \
    --vr-config vr_axes_policy.yaml --vr-topic "${TARGETS}/left/target" --vr-trigger-topic "${TARGETS}/left/trigger"
if [[ "$MODEL" == --datagen ]]; then
    NAME="$1" EPISODES="$2" SEED="$3" OUT="$4"
    shift 4
    mkdir -p "${OUT}/sessions"
    start recorder bash -c "cd '${RAI}' && source .venv/bin/activate && exec record record baxter.yaml \
        --session '${NAME}' --no-viz --exclude right --output '${OUT}/sessions'"
    recorder="${pids[-1]}"
    cd "${WS}/src/baxter_mujoco"
    start fleet uv run --group ros python -m baxter_mujoco.fleet log "${OUT}/fleet.npz"
    fleet="${pids[-1]}"
    sleep 10  # the recorder subscribed
    # It can abort on exit, after its last episode (a ROS thread at interpreter shutdown): its saved episodes
    # count, which sim_fleet.sh checks, not its exit status
    uv run --group ros python -m baxter_mujoco.datagen.generate --task cup --episodes "$EPISODES" --seed "$SEED" "$@" \
        || echo "generator exited with $?"
    sleep 3
    # The recorder takes the first Ctrl+C as the end of an episode and another as the end of the session; the
    # logger saves on its first. Wait for both, so neither is cut off when the container stops.
    for p in "$recorder" "$fleet"; do
        for _ in $(seq 30); do
            kill -0 "$p" 2>/dev/null || break
            kill -INT -- "-${p}" 2>/dev/null || true
            sleep 2
        done
    done
    exit 0
fi
stop_recording() {  # the recorder takes a first Ctrl+C as the end of an episode, another as the session's
    for p in "$@"; do
        for _ in $(seq 30); do
            kill -0 "$p" 2>/dev/null || break
            kill -INT -- "-${p}" 2>/dev/null || true
            sleep 2
        done
    done
}
CORRECT=""
if [[ "$MODEL" == --correct ]]; then
    MODEL="$1" NAME="$2" OUT="$3" CORRECT=1
    shift 3
    mkdir -p "${OUT}/sessions"
    start recorder bash -c "cd '${RAI}' && source .venv/bin/activate && exec record record baxter.yaml \
        --session '${NAME}' --no-viz --exclude right --output '${OUT}/sessions'"
    recorder="${pids[-1]}"
    cd "${WS}/src/baxter_mujoco"
    start fleet uv run --group ros python -m baxter_mujoco.fleet log "${OUT}/fleet.npz"
    fleet="${pids[-1]}"
fi
# shellcheck disable=SC2016  # the outer double quotes expand ${RAI} and ${MODEL}; the inner single quotes keep paths whole
start policy bash -c "cd '${RAI}' && source launch/env.sh && exec ros2 launch launch/policy.launch.py \
    model:='${MODEL}' config:=configs/baxter.yaml device:=cuda${ADAPTER:+ adapter:='${ADAPTER}' alpha:=1.0}"
cd "${WS}/src/baxter_mujoco"
if [[ -n "$CORRECT" ]]; then
    # its saved episodes count (sim_correct_fleet.sh checks them), not an abort at interpreter shutdown
    uv run --group ros python -m baxter_mujoco.datagen.correct --task cup "$@" || echo "corrector exited with $?"
    sleep 3
    stop_recording "$recorder" "$fleet"
    exit 0
fi
uv run --group ros python -m baxter_mujoco.datagen.evaluate --task cup "$@"
