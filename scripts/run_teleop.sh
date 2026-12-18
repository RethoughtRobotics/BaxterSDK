#!/bin/bash
# Teleop Baxter's arms (VR by default) in a Terminator window (tmux without a display; left detached
# when not run from a terminal, e.g. in a cluster job).
# Usage: scripts/run_teleop.sh [--left|--right|--both] [options] [teleop options]
#   --left, --right, --both  arms (default: both)
#   --session NAME           record episodes to rethought_ai/recorder/data/NAME (implies --record) and export
#                            each one to a LeRobot dataset as soon as it is saved. NAME's underscores are the
#                            task prompt's spaces: --session Pick_up_the_object stores "Pick up the object"
#                            with every frame. Dataset: recorder/data/datasets/NAME_measured_lead6_inpainted.
#                            Quitting the recorder joins the exported episodes; push to the Hub afterwards.
#   --record                 run the RethoughtAI recorder below the teleop
#   --policy                 play the policy (rethought_ai scripts/run_inference) instead of VR: its TCP
#                            target stream through the VR servo, IK and jerk-limited raw output (as
#                            --policy-target), with cuff steering on: while the policy drives, hold the
#                            cuff and push to steer it, the policy still driving; otherwise a squeeze is zero-g
#   --policy-plan            the policy's plan through the replay stream (--input plan) instead
#   --steer, --no-steer      cuff steering on or off with any policy mode (on by default with --policy)
#   --torque                 with --policy: setpoints to the robot-side torque loop (src/baxter_teleop/ros1/
#                            torque_executor.py, which the baxter-zenoh bridge container runs), never to Baxter; with
#                            --policy-plan: the plan in position mode, through the torque loop only while the
#                            cuff is held (the torque slider shares it there)
#   --stiffness              cuff steering by stiffness instead (baxter_teleop/inputs/stiffness.py): held, the arm
#                            softens on the policy's plan by the teleop node's stiffness slider (0 stiff, 1 zero-g);
#                            sliders (both arms together): python -m baxter_teleop.diagnostics.cuff_sliders;
#                            live corrections plot: python -m baxter_teleop.diagnostics.correction_plot
#   --policy-target          follow the policy's TCP target stream as a VR controller (servo and IK):
#                            for policies trained on teleop goals, which that servo was chasing
#   --takeover [nudge]       with --policy-target: touch your controller's trackpad to drive the arm
#                            (trigger: gripper), lift to hand back; with nudge, the policy keeps driving
#                            and your hand motion is added as an offset that fades after you lift.
#                            Engage the policy with rethought_ai scripts/start (or the right stick),
#                            since the touch is then no deadman
#   --swap                   you stand beside Baxter, not facing it
#   --no-gripper             the VR trigger and going home leave the gripper alone
#   --binary-gripper [B]     the trigger (VR or the policy's gripper plan; 0 open, 1 closed) only opens or
#                            closes the gripper fully: at or below B open, at or above 1 - B closed, between
#                            it keeps its last state (B up to 0.5; default 0.5: closed at or above half way)
#   --no-collision-avoidance Baxter's own collision avoidance off while each arm's teleop runs (its
#                            suppress topic at 10 Hz), so the hands can come close, e.g. in two-arm
#                            assembly; nothing then stops the arms hitting each other or the body
#   --camera                 start the third_eye camera (default when recording or running a policy)
#   --zed                    use the ZED camera as third_eye (implies --camera; default camera type)
#   --realsense              use the RealSense D435i as third_eye (implies --camera)
#   --no-camera              do not start the third_eye camera (default for manual teleop)
#   --viz                    open Rerun viewer and live correction plot GUIs (off by default)
#   --no-viz                 disable viewer/plot GUIs (default; kept for compatibility)
#   teleop options           any option of python -m baxter_teleop, listed below

# Defaults come from src/baxter_teleop/config/teleop.yaml; options given here override them. Raw
# output bypasses Baxter's collision avoidance. --policy maps the policy's targets 1:1
# (config/vr_axes_policy.yaml: no deadband or smoothing).
# --swap sets swap_hands false: x/y of the axis maps negated, each arm driven by its own hand's
# controller (default: facing Baxter, hands crossed).
# --both runs one teleop per arm side by side, each reading its own keys and /vive/{hand}/ input,
# except B: either controller's B sends both arms home.
# Recording, VR or kinesthetic, is the same command (--session NAME): drive with the controllers, or
# squeeze a cuff and guide the arm by hand, its dash/circle buttons closing/opening the gripper.
# Episodes: Show starts/stops, OK saves, Back discards (left navigator), or both thumbsticks pushed
# the same way for 2 s (north start, south stop, east save, west discard). The right navigator's
# OK sends both arms home (as B). With one arm the recorder skips the other arm's topics.
# The third_eye camera starts in the background unless running; it keeps running after the teleop
# (teardown.sh stops it). --zed (default) launches the ZED via third_eye_zed.launch.py; --realsense
# launches the RealSense D435i via rs_launch.py. Without a camera on USB it warns and goes on.

if [[ " $* " =~ \ (-h|--help)\  ]]; then
    sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"
    source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
    echo; echo 'Teleop options:'
    "$PY" -m baxter_teleop --help | sed -n '/^options:/,$p' | tail -n +2
    exit 0
fi

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${SCRIPT_DIR}/.."
RAI_DIR="$(realpath "${SCRIPT_DIR}/../../rethought_ai")"
# --left / --right / --both pick the arms (default both); --arm X is passed through as before
ARMS=""
GIVEN_ARM=""
ARGS=()  # passed to every teleop, each element one argument
SWAP=""
RECORD=""
CAMERA=""
CAMERA_SET=""
CAMERA_TYPE=zed
SESSION=""
TASK=""
POLICY=""
STEER=""
STIFFNESS=""
TORQUE=""
TAKEOVER=""
NO_VIZ=1
NO_COLLISION=""
while (( $# )); do
    case "$1" in
        --left)  ARMS="left" ;;
        --right) ARMS="right" ;;
        --both)  ARMS="left right" ;;
        --arm|--arm=*)
            if [[ "$1" == --arm ]]; then
                GIVEN_ARM="${2:-}"
            else
                GIVEN_ARM="${1#*=}"
            fi
            case "$GIVEN_ARM" in
                left|right) ;;
                *) echo "ERROR: --arm needs left or right" >&2; exit 1 ;;
            esac
            ARGS+=(--arm "$GIVEN_ARM")
            [[ "$1" != --arm ]] || shift
            ;;
        --record) RECORD=1 ;;
        --session|--session=*)
            if [[ "$1" == --session ]]; then SESSION="${2:-}"; shift; else SESSION="${1#*=}"; fi
            # A name, never the next flag: "--session --policy" once created a session called --policy.
            if [[ ! "$SESSION" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]]; then
                echo "ERROR: --session needs a name (letters, digits, _ . -), e.g. Pick_up_the_object, got '${SESSION}'" >&2; exit 1
            fi
            if [[ "$SESSION" == *_ || "$SESSION" == *__* ]]; then
                echo "ERROR: --session ${SESSION}: an underscore is a space in the prompt, so no trailing or double one" >&2; exit 1
            fi
            TASK="${SESSION//_/ }"
            RECORD=1 ;;
        --camera) CAMERA=1; CAMERA_SET=1 ;;
        --no-camera) CAMERA=""; CAMERA_SET=1 ;;
        --zed) CAMERA=1; CAMERA_SET=1; CAMERA_TYPE=zed ;;
        --realsense) CAMERA=1; CAMERA_SET=1; CAMERA_TYPE=realsense ;;
        --policy) POLICY=target; STEER=${STEER:-1} ;;
        --policy-plan) POLICY=plan ;;
        --policy-target) POLICY=target ;;
        --steer) STEER=1 ;;
        --no-steer) STEER=0 ;;
        --stiffness) STEER=1; STIFFNESS=1 ;;
        --torque) STEER=0; TORQUE=1 ;;
        --takeover)
            TAKEOVER=replace
            if [[ "${2:-}" == replace || "${2:-}" == nudge ]]; then TAKEOVER="$2"; shift; fi ;;
        --viz) NO_VIZ="" ;;
        --no-viz) NO_VIZ=1 ;;
        --no-collision-avoidance) NO_COLLISION=1 ;;
        --swap)  SWAP=1; ARGS+=(--swap-hands false) ;;
        *)       ARGS+=("$1") ;;
    esac
    shift
done
[[ -z "$ARMS" && -z "$GIVEN_ARM" ]] && ARMS="left right"
if [[ -z "$CAMERA_SET" && ( -n "$RECORD" || -n "$POLICY" ) ]]; then CAMERA=1; fi
# The control settings are the teleop's own defaults (teleop.yaml); --policy adds its own mapping
# (vr_axes_policy.yaml) and topics in teleop_cmd.
if [[ -n "$TAKEOVER" && "$POLICY" != target ]]; then
    echo "ERROR: --takeover overrides a policy's target stream: use it with --policy-target." >&2; exit 1
fi
[[ "$STEER" == 0 ]] && STEER=""
if [[ -n "$STEER" && -z "$POLICY" ]]; then
    echo "ERROR: --steer steers a policy: use it with --policy, --policy-plan or --policy-target." >&2; exit 1
fi
if [[ -n "$POLICY" && -n "$SWAP" ]]; then
    echo "ERROR: --swap with --policy would mirror the policy's targets (x/y negated)." >&2; exit 1
fi
ARGS=(--input vr "${ARGS[@]}")
read -ra ARM_LIST <<< "${ARMS:-given}"  # "given": one teleop using the --arm from ARGS
# Two arms: either controller's B homes both (each teleop listens to both B buttons).
if (( ${#ARM_LIST[@]} == 2 )); then ARGS+=(--vr-b-button-topic /vive/left/b_button /vive/right/b_button); fi

# Each pane sources env.sh. The python is spelled out instead of $PY: the terminal backend runs the
# command through one more shell, which would expand $PY first, to nothing.
teleop_cmd() {  # $1: arm, or empty when --arm was given directly
    local arm="${1:-$GIVEN_ARM}" policy_args="" suppress="" unsuppress=""
    if [[ -n "$NO_COLLISION" ]]; then  # Baxter re-enables avoidance once the messages stop (Ctrl+C, exit)
        suppress="ros2 topic pub -r 10 /robot/limb/${arm}/suppress_collision_avoidance std_msgs/msg/Empty '{}' > /dev/null 2>&1 \
  & suppress=\$!; echo 'Collision avoidance suppressed on the ${arm} arm while this teleop runs'; "
        unsuppress=" kill \$suppress;"
    fi
    if [[ "$POLICY" == plan ]]; then
        policy_args=" --input plan --vr-config vr_axes_policy.yaml --vr-trigger-topic /policy/${arm}/trigger${STEER:+ --steer}${STIFFNESS:+ --stiffness}${TORQUE:+ --torque}"
    elif [[ "$POLICY" == target ]]; then
        policy_args=" --vr-config vr_axes_policy.yaml --vr-topic /policy/${arm}/target --vr-trigger-topic /policy/${arm}/trigger${TAKEOVER:+ --takeover $TAKEOVER}${STEER:+ --steer}${STIFFNESS:+ --stiffness}${TORQUE:+ --torque}"
    fi
    echo "echo \$\$ > '${STATE_DIR}/pane_${arm}.pid'
trap \"touch '${STATE_DIR}/done_${arm}'\" EXIT
cd '${WS_DIR}' \
  && source '${SCRIPT_DIR}/env.sh' \
  && { ${suppress}'${WS_DIR}/.venv-ros/bin/python' -m baxter_teleop$(printf ' %q' "${ARGS[@]}")${1:+ --arm $1}${policy_args};${unsuppress} }"
}
# RethoughtAI recorder; baxter_core_msgs (its button messages) come from the Baxter workspace. With a session,
# adapt lerobot --watch exports each saved episode beside it (measured labels led 6 steps, the grippers always, even
# with --no-gripper, which only keeps the teleop off them: a policy may still use them; the live-inpainted third_eye)
# and joins them when the recorder quits: Ctrl+C (SIGINT) is what makes it join, and set -m gives it its
# own process group, as bash otherwise starts a script's background job with SIGINT ignored.
record_cmd() {
    local exporter_cmd="" joined=""
    if [[ -n "$SESSION" ]]; then
        local arms config=configs/baxter_inpainted.yaml dataset="${SESSION}_measured_lead6_inpainted"
        arms=$(IFS=,; echo "${ARM_LIST[*]/given/$GIVEN_ARM}")
        (( ${#ARM_LIST[@]} > 1 )) && config=configs/baxter_bimanual_inpainted.yaml
        # the folder first: the exporter starts before the recorder makes it, and refuses a missing session
        exporter_cmd="mkdir -p recorder/data/$(printf %q "$SESSION") recorder/data/datasets; \
  adapt lerobot recorder/data/$(printf %q "$SESSION") --config ${config} --arms ${arms} --labels measured \
  --lead 6 --gripper --task $(printf %q "$TASK") --repo-id andnetdeboer/${dataset} \
  --output recorder/data/datasets/${dataset} --watch > recorder/data/datasets/${dataset}.export.log 2>&1 & exporter=\$!; \
  echo 'Exporting each saved episode to recorder/data/datasets/${dataset} (log: ${dataset}.export.log)'; "
        # Rollouts (the live window's policy mode: SESSION/rollouts) export apart, each frame marked by whether a
        # person corrected it; the trainer learns those frames only.
        local rollouts="${SESSION}_rollouts_measured_lead6_inpainted"
        exporter_cmd+="mkdir -p recorder/data/$(printf %q "$SESSION")/rollouts; \
  adapt lerobot recorder/data/$(printf %q "$SESSION")/rollouts --config ${config} --arms ${arms} --labels measured \
  --lead 6 --gripper --intervention --task $(printf %q "$TASK") --repo-id andnetdeboer/${rollouts} \
  --output recorder/data/datasets/${rollouts} --watch > recorder/data/datasets/${rollouts}.export.log 2>&1 & rollout_exporter=\$!; "
        joined=" kill -INT \$exporter \$rollout_exporter; echo 'Joining the exported episodes...'; wait \$exporter; wait \$rollout_exporter; tail -n 2 recorder/data/datasets/${dataset}.export.log;"
    fi
    # The single quotes go into the pane's command so a session name stays one word; ${SESSION} expands here.
    # shellcheck disable=SC2016
    echo "echo \$\$ > '${STATE_DIR}/pane_record.pid'
VIZ_PIDS=()
cleanup_prompt() {
    for p in \"\${VIZ_PIDS[@]}\"; do kill \"\$p\" 2>/dev/null || true; done
}
trap cleanup_prompt EXIT
trap 'exit 130' INT TERM HUP
cd '${RAI_DIR}' \
  && source '${SCRIPT_DIR}/env.sh' \
  && source .venv/bin/activate \
  && { ${exporter_cmd:+set -m; }${exporter_cmd}record record baxter.yaml${SESSION:+ --session '${SESSION}'}${OTHER_ARM:+ --exclude ${OTHER_ARM}}${NO_VIZ:+ --no-viz};${joined} }"
}
# One arm: the recorder skips the other side's topics (camera, teleop, gripper)
OTHER_ARM=""
if (( ${#ARM_LIST[@]} == 1 )); then
    case "${ARM_LIST[0]/given/$GIVEN_ARM}" in
        left)  OTHER_ARM=right ;;
        right) OTHER_ARM=left ;;
    esac
fi

# Two teleops on one arm fight (one servoing, the other holding or homing it): refuse to start one.
for arm in "${ARM_LIST[@]}"; do
    [[ "$arm" == given ]] && arm="$GIVEN_ARM"
    if running=$(pgrep -f "[-]m baxter_teleop( .*)? --arm ${arm}( |$)"); then
        echo "ERROR: a ${arm} arm teleop is already running (pid ${running//$'\n'/ }). Quit it first (ESC in its pane)." >&2
        exit 1
    fi
done

third_eye_running() {
    pgrep -f "[r]ealsense2_camera_node.*third_eye" >/dev/null \
        || pgrep -f "[c]omponent_container.*third_eye" >/dev/null
}
if [[ -n "$CAMERA" ]] && ! third_eye_running; then
    if [[ "$CAMERA_TYPE" == realsense ]]; then
        if ! grep -qs RealSense /sys/bus/usb/devices/*/product; then
            echo "WARNING: no RealSense on USB: the third_eye camera is not running. Plug it in and rerun," >&2
            echo "         or pass --no-camera. Recordings and policies (--record, --policy) need it." >&2
            CAMERA=""
        fi
    elif [[ "$CAMERA_TYPE" == zed ]]; then
        if ! grep -qsE 'ZED|STEREOLABS' /sys/bus/usb/devices/*/product \
            && ! grep -qsx '2b03' /sys/bus/usb/devices/*/idVendor; then
            echo "WARNING: no ZED on USB: the third_eye camera is not running. Plug it in and rerun," >&2
            echo "         or pass --no-camera. Recordings and policies (--record, --policy) need it." >&2
            CAMERA=""
        fi
    fi
fi
if [[ -n "$CAMERA" ]] && ! third_eye_running; then
    CAMERA_LOG="${XDG_RUNTIME_DIR:-/tmp}/baxter_teleop/third_eye.log"
    mkdir -p "$(dirname "$CAMERA_LOG")"
    if [[ "$CAMERA_TYPE" == realsense ]]; then
        THIRD_EYE_YAML="$(ros2 pkg prefix baxter_interface)/share/baxter_interface/config/third_eye.yaml"
        setsid bash -c "source '${SCRIPT_DIR}/env.sh' && exec ros2 launch realsense2_camera rs_launch.py camera_namespace:=cameras camera_name:=third_eye \
            config_file:='${THIRD_EYE_YAML}'" \
            > "$CAMERA_LOG" 2>&1 < /dev/null &
    elif [[ "$CAMERA_TYPE" == zed ]]; then
        setsid bash -c "source '${SCRIPT_DIR}/env.sh' && exec ros2 launch baxter_interface third_eye_zed.launch.py" \
            > "$CAMERA_LOG" 2>&1 < /dev/null &
    fi
    echo "third_eye ${CAMERA_TYPE} camera starting (log: ${CAMERA_LOG})"
fi

# Wrist camera processing (baxter_interface cameras): skips when the MuJoCo sim already renders processed streams.
if ! pgrep -f "[b]axter_mujoco.cameras" >/dev/null && ! pgrep -f "[b]axter_interface/lib/baxter_interface/cameras" >/dev/null && ! pgrep -f "[r]os2.*baxter_interface.*cameras" >/dev/null; then
    WRIST_CAM_LOG="${XDG_RUNTIME_DIR:-/tmp}/baxter_teleop/cameras.log"
    mkdir -p "$(dirname "$WRIST_CAM_LOG")"
    setsid bash -c "source '${SCRIPT_DIR}/env.sh' && exec ros2 launch baxter_interface cameras.launch.xml" \
        > "$WRIST_CAM_LOG" 2>&1 < /dev/null &
    echo "wrist camera processing starting (log: ${WRIST_CAM_LOG})"
fi

# One script per pane, run by either terminal backend: the teleop per arm and, below, record_teleop.sh
# typed in and waiting for Enter, or with --record the RethoughtAI recorder.
RUN_DIR="${XDG_RUNTIME_DIR:-/tmp}/baxter_teleop"
STATE_DIR="${RUN_DIR}/state_$$"
mkdir -p "$RUN_DIR" "$STATE_DIR"
for arm in "${ARM_LIST[@]}"; do
    teleop_cmd "${arm/given/}" > "${RUN_DIR}/teleop_${arm}.sh"
done
if [[ -n "$RECORD" ]]; then
    record_cmd > "${RUN_DIR}/record_prompt.sh"
else
    # The bag prompt streams nothing to Rerun, so the recorder's viewer runs beside it for the pane's life (closing
    # the window hangs it up); not with --no-viz.
    viewer=""
    if [[ -z "$NO_VIZ" ]]; then
        viewer="(cd '${RAI_DIR}' && source '${SCRIPT_DIR}/env.sh' && source .venv/bin/activate && exec record view baxter.yaml${OTHER_ARM:+ --exclude ${OTHER_ARM}}) > /dev/null 2>&1 & VIZ_PIDS+=(\$!)"
    fi
    cat > "${RUN_DIR}/record_prompt.sh" <<PROMPT
echo \$\$ > '${STATE_DIR}/pane_record.pid'
VIZ_PIDS=()
cleanup_prompt() {
    for p in "\${VIZ_PIDS[@]}"; do kill "\$p" 2>/dev/null || true; done
}
trap cleanup_prompt EXIT
trap 'exit 130' INT TERM HUP
${viewer}
_prompt_pid=\$\$
(
    while true; do
        done_count=0
        for f in '${STATE_DIR}'/done_*; do [[ -e "\$f" ]] && ((done_count++)); done
        (( done_count >= ${#ARM_LIST[@]} )) && break
        sleep 0.3
    done
    kill -TERM "\$_prompt_pid" 2>/dev/null || true
) &
_watcher_pid=\$!
VIZ_PIDS+=("\$_watcher_pid")
cd '${SCRIPT_DIR}'
echo 'Press Enter to record this session (edit the label first if you like). Ctrl+C stops recording.'
if read -e -p '\$ ' -i './record_teleop.sh baseline' cmd; then
    kill "\$_watcher_pid" 2>/dev/null || true
    history -s "\$cmd" && eval "\$cmd"
fi
PROMPT
fi

# The correction plot (cuff, correction, commanded torques) runs beside the record pane for its life; not with --no-viz.
if [[ -z "$NO_VIZ" && -n "${DISPLAY:-}" ]]; then
    plot_arm=both
    if (( ${#ARM_LIST[@]} == 1 )) && [[ -n "${ARM_LIST[0]/given/$GIVEN_ARM}" ]]; then plot_arm="${ARM_LIST[0]/given/$GIVEN_ARM}"; fi
    sed -i "/^trap cleanup_prompt EXIT$/a (source '${SCRIPT_DIR}/env.sh' \&\& exec '${WS_DIR}/.venv-ros/bin/python' -m baxter_teleop.diagnostics.correction_plot --arm ${plot_arm}) > /dev/null 2>\&1 \& VIZ_PIDS+=(\$!)" \
        "${RUN_DIR}/record_prompt.sh"
fi

if [[ -n "${DISPLAY:-}" ]] && command -v terminator >/dev/null; then
    # Teleop on top (one pane per arm, left arm on the left, first one focused), the record pane below.
    {
        echo '[global_config]'
        echo '  suppress_multiple_term_dialog = True'
        { sed -n '/^\[profiles\]/,/^\[[a-z]/p' ~/.config/terminator/config 2>/dev/null || true; } | sed '$d'
        cat <<LAYOUT
[layouts]
  [[teleop]]
    [[[window0]]]
      type = Window
      parent = ""
      title = Baxter teleop
      last_active_term = 00000000-0000-0000-0000-000000000010
    [[[panes]]]
      type = VPaned
      parent = window0
    [[[record]]]
      type = Terminal
      parent = panes
      order = 1
      profile = default
      uuid = 00000000-0000-0000-0000-000000000002
      command = bash ${RUN_DIR}/record_prompt.sh
LAYOUT
        TOP=panes
        if (( ${#ARM_LIST[@]} > 1 )); then
            printf '    [[[arms]]]\n      type = HPaned\n      parent = panes\n      order = 0\n'
            TOP=arms
        fi
        for i in "${!ARM_LIST[@]}"; do
            printf '    [[[teleop_%s]]]\n      type = Terminal\n      parent = %s\n      order = %d\n      profile = default\n      uuid = 00000000-0000-0000-0000-00000000001%d\n      command = bash %s/teleop_%s.sh\n' \
                "${ARM_LIST[$i]}" "$TOP" "$i" "$i" "$RUN_DIR" "${ARM_LIST[$i]}"
        done
    } > "${RUN_DIR}/terminator.config"
    # Left half of the desktop work area (RViz from run_sim_teleop.sh takes the right half).
    if read -r X Y W H < <(xprop -root _NET_WORKAREA 2>/dev/null | tr -d ',' | awk '{print $3, $4, $5, $6}'); then
        sed -i "s|      title = Baxter teleop|      title = Baxter teleop\n      position = ${X}:${Y}\n      size = $((W / 2)), ${H}\n      maximised = False|" \
            "${RUN_DIR}/terminator.config"
    fi
    terminator -u -g "${RUN_DIR}/terminator.config" -l teleop --working-directory "${WS_DIR}" &
    TERM_PID=$!
    cleanup_run() {
        local f p
        for f in "${STATE_DIR}"/*.pid; do
            [[ -r "$f" ]] || continue
            p=$(<"$f")
            if [[ -n "$p" ]]; then
                pkill -INT -P "$p" 2>/dev/null || true
                kill -INT "$p" 2>/dev/null || true
            fi
        done
        sleep 0.2
        kill "$TERM_PID" 2>/dev/null || true
        for f in "${STATE_DIR}"/*.pid; do
            [[ -r "$f" ]] || continue
            p=$(<"$f")
            if [[ -n "$p" ]]; then
                pkill -TERM -P "$p" 2>/dev/null || true
                kill -TERM "$p" 2>/dev/null || true
            fi
        done
        rm -rf "$STATE_DIR"
    }
    trap cleanup_run EXIT
    trap 'exit 130' INT TERM HUP
    echo "Teleop opened in a new Terminator window (one pane per arm, recorder ready below). Ctrl+C here or ESC in teleop to close."
    wait "$TERM_PID" 2>/dev/null || true
else
    # tmux: one window per arm, then the recorder with --record
    for arm in "${ARM_LIST[@]}"; do
        cmd="bash $(printf %q "${RUN_DIR}/teleop_${arm}.sh")"
        if [[ -n "${TMUX:-}" ]]; then
            tmux new-window -n "teleop-${arm}" "$cmd"
        elif tmux has-session -t baxter-teleop 2>/dev/null; then
            tmux new-window -t baxter-teleop -n "teleop-${arm}" "$cmd"
        else
            tmux new-session -d -s baxter-teleop -n "teleop-${arm}" "$cmd"
        fi
    done
    if [[ -n "$RECORD" ]]; then  # the teleop windows above made sure a session exists
        cmd="bash $(printf %q "${RUN_DIR}/record_prompt.sh")"
        if [[ -n "${TMUX:-}" ]]; then tmux new-window -n record "$cmd"
        else tmux new-window -t baxter-teleop -n record "$cmd"; fi
    fi
    [[ -n "${TMUX:-}" || ! -t 0 ]] || tmux attach -t baxter-teleop
fi
