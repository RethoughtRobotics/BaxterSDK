# Sourced (bash or zsh) by scripts here and teleop terminals: detects ROS 2 (lyrical, kilted, or jazzy),
# sources this workspace, exposes .venv-ros packages, configures rmw_zenoh, and sets shared paths.
# Each *_DIR can be overridden from the environment. ROS_DOMAIN_ID is left as exported (unset = 0).
# shellcheck shell=bash disable=SC2034  # its variables are for the scripts that source it

if [[ -n "${ZSH_VERSION:-}" ]]; then
    _ros_ext="zsh"
    _env_file="$(eval 'printf "%s" "${(%):-%x}"')"
    SCRIPT_DIR="$(cd "$(dirname "$_env_file")" && pwd)"
    unset _env_file
else
    _ros_ext="bash"
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
fi

WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
SIM_DIR="${SIM_DIR:-${WS_DIR}/src/baxter_mujoco}"
RAI_DIR="${RAI_DIR:-$(realpath -m "${WS_DIR}/../rethought_ai")}"
DATA_DIR="${DATA_DIR:-$(realpath -m "${WS_DIR}/../data")}"
PY="${PY:-${WS_DIR}/.venv-ros/bin/python}"

# Detect active or newest supported ROS 2 distribution (lyrical, kilted, jazzy).
if [[ -z "${ROS_DISTRO:-}" ]]; then
    for _d in lyrical kilted jazzy; do
        if [[ -f "/opt/ros/${_d}/setup.${_ros_ext}" ]]; then
            ROS_DISTRO="$_d"
            break
        fi
    done
    unset _d
fi
if [[ -z "${ROS_DISTRO:-}" || ! -f "/opt/ros/${ROS_DISTRO}/setup.${_ros_ext}" ]]; then
    echo "ERROR: No supported ROS 2 distro (jazzy, kilted, lyrical) found in /opt/ros" >&2
    unset _ros_ext
    # shellcheck disable=SC2317
    return 1 2>/dev/null || exit 1
fi

STACK_PROCESSES='baxter_sdk/(install|build|\.venv)|rethought_ai/(\.venv|launch)|policy\.launch\.py'
STACK_PROCESSES+='|baxter_mujoco[.](baxter_ros|sim)|baxter_interface|baxter_teleop|baxter_tools|baxter_examples|move_group'
STACK_PROCESSES+='|robot_state_publisher|joint_state_publisher|realsense2_camera|rs_launch\.py|zed_wrapper|third_eye_zed\.launch\.py|rviz2'
STACK_PROCESSES+='|ros2 bag (record|play)|rmw_zenohd|ros2cli\.daemon'
STACK_PROCESSES+='|(run_sim_teleop|run_teleop|launch_sim|view_teleop_frames|record_teleop)\.sh'
export STACK_PROCESSES

# ROS setup files read unset variables: source them with nounset off, then restore the caller's setting.
[[ $- == *u* ]] && _env_nounset=1
set +u
# shellcheck source=/dev/null
source "/opt/ros/${ROS_DISTRO}/setup.${_ros_ext}"
if [[ -f "${WS_DIR}/install/setup.${_ros_ext}" ]]; then
    # shellcheck source=/dev/null
    source "${WS_DIR}/install/setup.${_ros_ext}"
elif [[ -f "${WS_DIR}/.install_${ROS_DISTRO}/setup.${_ros_ext}" ]]; then
    # shellcheck source=/dev/null
    source "${WS_DIR}/.install_${ROS_DISTRO}/setup.${_ros_ext}"
fi
[[ -n "${_env_nounset:-}" ]] && set -u
unset _env_nounset _ros_ext

# Expose .venv-ros site-packages (e.g. ruckig) for ros2 launch / ros2 run without overriding system Python.
for _sp in "${WS_DIR}"/.venv-ros/lib/python*/site-packages; do
    if [[ -d "$_sp" ]]; then
        case ":${PYTHONPATH:-}:" in
            *":${_sp}:"*) ;;
            *) export PYTHONPATH="${_sp}${PYTHONPATH:+:${PYTHONPATH}}" ;;
        esac
        break
    fi
done
unset _sp

export RMW_IMPLEMENTATION=rmw_zenoh_cpp ZENOH_ROUTER_CHECK_ATTEMPTS=-1
