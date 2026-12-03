#!/bin/bash
# Corrections of one checkpoint from many sims at once, headless, as the robot's were collected: the policy
# runs and the scripted expert takes over when it fails (baxter_mujoco.datagen.correct), each sim one image
# container (docker/sim/eval.sh: its own network, policy server and RethoughtAI recorder). The sims' sessions
# are merged and exported as the robot's correction rollouts are (adapt corrections --whole, then adapt
# lerobot --intervention), pushed public to the Hub, and a video of all of them at work rendered.
# Usage: scripts/sim_correct_fleet.sh MODEL NAME CORRECTIONS [--region id|ood] [--robots N] [--seed S] [--gpus G] [--out DIR] [--no-push]
#   MODEL        checkpoint directory (a pretrained_model folder), under OUT's parent or the home directory
#   NAME         session and dataset name (andnetdeboer/NAME)
#   CORRECTIONS  saved attempts with a takeover in all, shared out over the sims
#   --region     where the layouts are drawn (default: anywhere)
#   --robots     sims side by side (default 4: inference starves at more than 2 per GPU)
#   --seed       sim i tries the seeds S + 1000 i onwards (default 3000, clear of the eval seeds)
#   --gpus       GPUs the sims are spread over (default 1: GPU 0)
#   --out        where sessions, lines, dataset, logs and video go (default DATA_DIR/fleet/NAME)
# A rerun resumes: each sim's seeds already in its lines are skipped and its saved corrections counted.

if [[ " $* " =~ \ (-h|--help)\  ]]; then sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0; fi
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
MODEL="$(realpath "$1")" NAME="$2" CORRECTIONS="$3"
shift 3
ARGS=() ROBOTS=4 SEED=3000 GPUS=1 OUT="" PUSH=1
while (($#)); do
    case "$1" in
        --region) ARGS+=(--region "$2"); shift 2 ;;
        --robots) ROBOTS="$2"; shift 2 ;;
        --seed) SEED="$2"; shift 2 ;;
        --gpus) GPUS="$2"; shift 2 ;;
        --out) OUT="$2"; shift 2 ;;
        --no-push) PUSH=""; shift ;;
        *) echo "unknown option $1" >&2; exit 1 ;;
    esac
done
[[ -f "${MODEL}/config.json" ]] || { echo "no checkpoint at ${MODEL}" >&2; exit 2; }
OUT="$(realpath -m "${OUT:-${DATA_DIR:-$HOME/data}/fleet/${NAME}}")"
export MOUNT="${MOUNT:-$(dirname "$OUT")}"
mkdir -p "$OUT"
echo "$(date -Is) ${MODEL}: ${CORRECTIONS} corrections ${ARGS[*]:-} on ${ROBOTS} sims -> ${OUT}"

pids=()
names=()
trap 'docker kill "${names[@]}" > /dev/null 2>&1 || true' INT TERM
left="$CORRECTIONS"
for i in $(seq 0 $((ROBOTS - 1))); do
    n=$(((left + ROBOTS - i - 1) / (ROBOTS - i)))  # the rest shared out evenly
    left=$((left - n))
    ((n > 0)) || continue
    name="correct_${NAME}_${i}"
    names+=("$name")
    first=$((SEED + 1000 * i))
    LOG_DIR="$OUT/robot_${i}/logs" "${WS_DIR}/docker/sim/eval.sh" --gpu $((i % GPUS)) --name "$name" \
        --correct "$MODEL" "$NAME" "$OUT/robot_${i}" --seeds "${first}-$((first + 999))" --corrections "$n" \
        --out "$OUT/robot_${i}.jsonl" "${ARGS[@]}" > "$OUT/robot_${i}.log" 2>&1 &
    pids+=($!)
    echo "robot ${i}: seeds from ${first}, ${n} corrections"
done
status=0
for p in "${pids[@]}"; do wait "$p" || status=$?; done
((status == 0)) || { echo "a sim failed (exit ${status}); see ${OUT}/robot_*.log and robot_*/logs"; exit "$status"; }

cat "$OUT"/robot_*.jsonl > "$OUT/corrections.jsonl"
python3 - "$OUT/corrections.jsonl" "$CORRECTIONS" <<'PY'
import json, sys
rows = [json.loads(line) for line in open(sys.argv[1]) if line.strip()]
took = [r for r in rows if r['takeover_s'] is not None]
saved = [r for r in took if r['saved']]
print(f"{len(rows)} attempts: {sum(r['trigger'] is None for r in rows)} policy successes, {len(took)} takeovers "
      f"({len(saved)} saved, {sum(r['no_plan'] for r in rows)} with no plan); "
      f"expert {sum(r['takeover_s'] for r in saved):.0f} s, policy {sum(r['policy_s'] for r in saved):.0f} s in the saved")
for k in sorted({r['trigger'] for r in took}):
    print(f"  {k}: {sum(r['trigger'] == k for r in took)}")
still = sum(not r.get('moved', True) for r in saved)
print(f"  policy never left home: {still} of {len(saved)} saved")
if len(saved) < int(sys.argv[2]):
    sys.exit(f'expected {sys.argv[2]} saved corrections, got {len(saved)}; not exporting')
if 2 * still > len(saved):
    sys.exit('most takeovers came before the policy moved: likely starved (inference slower than its '
             'chunks; see policy.log p50), so fewer --robots; not exporting')
PY

# One session of every sim's episodes, renumbered in sim order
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

mapfile -t logs < <(find "$OUT" -mindepth 2 -maxdepth 2 -path "$OUT/robot_*/fleet.npz" | sort -V)
CORRECTIONS=1 LOG_DIR="$OUT/finish" "${WS_DIR}/docker/sim/eval.sh" --name "correct_${NAME}_finish" \
    --finish "$NAME" "$MERGED" "$OUT" "${PUSH:+1}" "${logs[@]}" 2>&1 | tee "$OUT/finish.log"
echo "$(date -Is) done: ${OUT}"
