# Sourced, never run, by the scripts here and the panes run_teleop.sh opens: detects ROS 2
# (jazzy, kilted, or lyrical), sources this workspace, configures rmw_zenoh, and sets shared paths.
# Each *_DIR can be overridden from the environment. ROS_DOMAIN_ID is left as exported (unset = 0).
# shellcheck shell=bash disable=SC2034  # its variables are for the scripts that source it

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
SIM_DIR="${SIM_DIR:-${WS_DIR}/src/baxter_mujoco}"
RAI_DIR="${RAI_DIR:-$(realpath -m "${WS_DIR}/../rethought_ai")}"
DATA_DIR="${DATA_DIR:-$(realpath -m "${WS_DIR}/../data")}"  # workspace data folder: every recording and result
PY="${PY:-${WS_DIR}/.venv-ros/bin/python}"  # ROS Python + ruckig (scripts/setup_uv.sh)

# Detect active or newest supported ROS 2 distribution (lyrical, kilted, jazzy)
if [[ -z "${ROS_DISTRO:-}" ]]; then
    for _d in lyrical kilted jazzy; do
        if [[ -f "/opt/ros/${_d}/setup.bash" ]]; then
            ROS_DISTRO="$_d"
            break
        fi
    done
    unset _d
fi
if [[ -z "${ROS_DISTRO:-}" || ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
    echo "ERROR: No supported ROS 2 distro (jazzy, kilted, lyrical) found in /opt/ros" >&2
    return 1 2>/dev/null || exit 1
fi

# This stack's processes, by command line: teardown.sh stops them, baxter_tools.provenance records them. Only
# what this stack starts, never every ROS process on the machine (a micro-ROS agent, Foxglove).
STACK_PROCESSES='baxter_sdk/(install|build|\.venv)|rethought_ai/(\.venv|launch)|policy\.launch\.py'
STACK_PROCESSES+='|baxter_mujoco[.](baxter_ros|sim)|baxter_interface|baxter_teleop|baxter_tools|baxter_examples|move_group'
STACK_PROCESSES+='|robot_state_publisher|joint_state_publisher|realsense2_camera|rs_launch\.py|zed_wrapper|third_eye_zed\.launch\.py|rviz2'
STACK_PROCESSES+='|ros2 bag (record|play)|rmw_zenohd|ros2cli\.daemon'
STACK_PROCESSES+='|(run_sim_teleop|run_teleop|launch_sim|view_teleop_frames|record_teleop)\.sh'
export STACK_PROCESSES

# The ROS setup files read unset variables: source them with nounset off, then restore the caller's.
[[ $- == *u* ]] && _env_nounset=1
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
    source "${WS_DIR}/install/setup.bash"
elif [[ -f "${WS_DIR}/.install_${ROS_DISTRO}/setup.bash" ]]; then
    source "${WS_DIR}/.install_${ROS_DISTRO}/setup.bash"
fi
[[ -n "${_env_nounset:-}" ]] && set -u
unset _env_nounset

# -1 skips rmw_zenoh's startup check for a router (unset tries once and warns, 0 waits forever).
# Either way a node joins the graph once a router is up.
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_ROUTER_CHECK_ATTEMPTS=-1
