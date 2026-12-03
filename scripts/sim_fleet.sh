#!/bin/bash
# Scripted sim demonstrations from many simulated Baxters at once, headless: one sim image container per
# robot (docker/sim, each its own network, so its own ROS graph), each with its own layout seed; their
# sessions merged into one, exported, pushed public to the Hub, and a video of all of them at work
# (baxter_mujoco.fleet). Runs where it is started, on a GPU machine with the image built; sim_server.sh
# starts it on the server.
# Usage: scripts/sim_fleet.sh NAME EPISODES [--region id|ood] [--robots N] [--seed S] [--gpus G] [--out DIR] [--no-push]
#   NAME       session and dataset name (andnetdeboer/NAME)
#   EPISODES   saved episodes in all, shared out over the robots
#   --robots   sims side by side (default 10)
#   --seed     robot i draws its layouts from seed S + i (default 0)
#   --gpus     GPUs the robots are spread over (default 1: GPU 0)
#   --out      where sessions, dataset, logs and video go (default DATA_DIR/fleet/NAME)

if [[ " $* " =~ \ (-h|--help)\  ]]; then sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0; fi
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
NAME="$1" EPISODES="$2"
shift 2
GEN_ARGS=() ROBOTS=10 SEED=0 GPUS=1 OUT="" PUSH=1
while (($#)); do
    case "$1" in
        --region) GEN_ARGS+=(--region "$2"); shift 2 ;;
        --robots) ROBOTS="$2"; shift 2 ;;
        --seed) SEED="$2"; shift 2 ;;
        --gpus) GPUS="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --no-push) PUSH=""; shift ;;
        *) echo "unknown option $1" >&2; exit 1 ;;
    esac
done
OUT="$(realpath -m "${OUT:-${DATA_DIR:-${WS_DIR}/../data}/fleet/${NAME}}")"
mkdir -p "$OUT"
echo "$(date -Is) ${ROBOTS} robots, ${EPISODES} episodes, ${GEN_ARGS[*]:-anywhere} -> ${OUT}"

pids=()
names=()
trap 'docker kill "${names[@]}" > /dev/null 2>&1 || true' INT TERM
left="$EPISODES"
for i in $(seq 0 $((ROBOTS - 1))); do
    n=$(((left + ROBOTS - i - 1) / (ROBOTS - i)))  # the rest shared out evenly
    left=$((left - n))
    ((n > 0)) || continue
    names+=("fleet_${NAME}_${i}")
    LOG_DIR="$OUT/robot_${i}/logs" MOUNT="$OUT" "${WS_DIR}/docker/sim/eval.sh" --gpu $((i % GPUS)) --name "fleet_${NAME}_${i}" \
        --datagen "$NAME" "$n" $((SEED + i)) "$OUT/robot_${i}" "${GEN_ARGS[@]}" > "$OUT/robot_${i}.log" 2>&1 &
    pids+=($!)
    echo "robot ${i}: seed $((SEED + i)), ${n} episodes"
done
status=0
for p in "${pids[@]}"; do wait "$p" || status=$?; done
((status == 0)) || { echo "a robot failed (exit ${status}); see ${OUT}/robot_*.log and robot_*/logs"; exit "$status"; }

# One session of every robot's episodes, renumbered in robot order
MERGED="$OUT/merged/$NAME"
rm -rf "$OUT/merged"
mkdir -p "$MERGED"
mapfile -t sessions < <(find "$OUT" -mindepth 3 -maxdepth 3 -path "$OUT/robot_*/sessions/$NAME" | sort -V)
k=0
for d in "${sessions[@]}"; do
    [[ -f "$MERGED/baxter.yaml" ]] || cp "$d/baxter.yaml" "$MERGED/"
    mapfile -t episodes < <(find "$d" -mindepth 1 -maxdepth 1 -name 'episode_*' | sort -V)
    for e in "${episodes[@]}"; do
        ln -s "$e" "$MERGED/$(printf 'episode_%03d' "$k")"
        k=$((k + 1))
    done
done
echo "merged ${k} episodes -> ${MERGED}"
((k == EPISODES)) || { echo "expected ${EPISODES} episodes, got ${k}; not exporting"; exit 1; }

mapfile -t logs < <(find "$OUT" -mindepth 2 -maxdepth 2 -path "$OUT/robot_*/fleet.npz" | sort -V)
LOG_DIR="$OUT/finish" MOUNT="$OUT" "${WS_DIR}/docker/sim/eval.sh" --name "fleet_${NAME}_finish" \
    --finish "$NAME" "$MERGED" "$OUT" "${PUSH:+1}" "${logs[@]}" 2>&1 | tee "$OUT/finish.log"
echo "$(date -Is) done: ${OUT}"
