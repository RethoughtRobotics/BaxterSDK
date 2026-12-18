#!/bin/bash
# Stop everything this stack started (sim, teleop, policy, recorders, camera, RViz, VR, routers).
# Usage: scripts/teardown.sh [--dry-run]
#   --dry-run  list what would be stopped

# Also removes stale ROS middleware shared memory from /dev/shm. The bridge container (the robot
# link) keeps running: stop it from its own terminal. The robot is not powered down: with the
# bridge and teleop gone it holds position.

if [[ " $* " =~ \ (-h|--help)\  ]]; then sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0; fi
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LIBSURVIVE_DIR="${LIBSURVIVE_DIR:-$(realpath "${SCRIPT_DIR}/../../libsurvive_ros2")}"
DRY=false
[[ "${1:-}" == --dry-run ]] && DRY=true

source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
PATTERN="$STACK_PROCESSES"

# Never stop this script or the shells that started it.
keep=" $$ "
p=$PPID
while [[ "$p" -gt 1 ]]; do keep+="$p "; p=$(ps -o ppid= -p "$p" | tr -d ' '); done
targets() { for pid in $(pgrep -u "$USER" -f -- "$PATTERN"); do [[ "$keep" == *" $pid "* ]] || echo "$pid"; done; }

mapfile -t pids < <(targets)
if $DRY; then
    echo "Would stop:"
    (( ${#pids[@]} )) && ps -o pid=,cmd= -p "${pids[*]}" | cut -c1-150 || echo "  no ROS processes"
else
    for sig in INT TERM KILL; do  # politely first, so nodes and the sim run their own shutdown
        (( ${#pids[@]} )) || break
        kill -"$sig" "${pids[@]}" 2>/dev/null
        for _ in 1 2 3 4 5 6 7 8 9 10; do sleep 0.2; mapfile -t pids < <(targets); (( ${#pids[@]} )) || break; done
    done
    (( ${#pids[@]} )) && echo "Could not stop: ${pids[*]}"
fi

if [[ -f "${LIBSURVIVE_DIR}/docker-compose.yml" ]] \
    && [[ -n "$(docker compose --project-directory "$LIBSURVIVE_DIR" ps -q 2>/dev/null)" ]]; then
    if $DRY; then echo "Would stop the libsurvive_ros2 VR container"
    else docker compose --project-directory "$LIBSURVIVE_DIR" stop >/dev/null 2>&1 && echo "Stopped the VR container"; fi
fi

shm=$(find /dev/shm -maxdepth 1 -user "$USER" \( -name 'fastrtps_*' -o -name 'sem.fastrtps_*' \
    -o -name 'fast_datasharing*' -o -name 'iceoryx*' -o -name '*zenoh*' -o -name 'cyclonedds*' \) 2>/dev/null)
if [[ -n "$shm" ]]; then
    if $DRY; then echo "Would remove from /dev/shm:"; echo "$shm"
    else echo "$shm" | xargs rm -f && echo "Removed $(echo "$shm" | wc -l) ROS shared-memory files"; fi
fi

$DRY || echo "Teardown done: no ROS processes, daemons or routers left (ros2 restarts its daemon on next use)."
bridge_ids=$(docker ps --format '{{.ID}} {{.Command}}' 2>/dev/null | awk '/run_bridge\.sh/{print $1}')
if [[ -n "$bridge_ids" ]]; then
    # shellcheck disable=SC2086
    echo "Note: bridge container still running. To stop it: docker stop" $bridge_ids
fi
