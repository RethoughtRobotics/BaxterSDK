#!/bin/bash
# Closed-loop sim evaluation of one checkpoint from many sims at once, headless: one sim image container per
# sim (docker/sim/eval.sh, each its own network, so its own ROS graph and policy server), the seeds shared
# out over them. Every attempt is one JSON line (baxter_mujoco.datagen.evaluate); the sims' lines are merged
# into OUT/eval.jsonl and the success rate printed. A rerun resumes: seeds already scored are skipped.
# Usage: scripts/sim_eval_fleet.sh MODEL OUT --seeds A-B [--region id|ood] [--robots N] [--gpus G] [evaluator args]
#   MODEL      checkpoint directory (a pretrained_model folder), under MOUNT or the home directory
#   OUT        where each sim's lines, logs and the merged eval.jsonl go
#   --seeds    the attempts' seeds, a contiguous range (default 1000-1049)
#   --robots   sims side by side (default 10)
#   --gpus     GPUs the sims are spread over (default 1: GPU 0)
# MOUNT (default: OUT's parent) is mounted into every container. LATENCY_MAX (ms, default 250) marks a run
# starved in OUT/latency.json when the policy servers' median inference p50 is above it.

if [[ " $* " =~ \ (-h|--help)\  ]]; then sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0; fi
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(realpath "${SCRIPT_DIR}/..")"
# shellcheck source=scripts/fleet_common.sh
source "${SCRIPT_DIR}/fleet_common.sh"
MODEL="$(realpath "$1")" OUT="$(realpath -m "$2")"
shift 2
EVAL_ARGS=() SEEDS=1000-1049 ROBOTS=10 GPUS=1
while (($#)); do
    case "$1" in
        --seeds) SEEDS="$2"; shift 2 ;;
        --robots) ROBOTS="$2"; shift 2 ;;
        --gpus) GPUS="$2"; shift 2 ;;
        *) EVAL_ARGS+=("$1"); shift ;;
    esac
done
[[ -f "${MODEL}/config.json" ]] || { echo "no checkpoint at ${MODEL}" >&2; exit 2; }
[[ "$SEEDS" =~ ^([0-9]+)-([0-9]+)$ ]] || { echo "--seeds must be a range A-B" >&2; exit 2; }
FIRST="${BASH_REMATCH[1]}" LAST="${BASH_REMATCH[2]}"
export MOUNT="${MOUNT:-$(dirname "$OUT")}"
mkdir -p "$OUT"
echo "$(date -Is) ${MODEL} seeds ${SEEDS} ${EVAL_ARGS[*]:-} on ${ROBOTS} sims -> ${OUT}"

pids=()
names=()
trap 'docker kill "${names[@]}" > /dev/null 2>&1 || true' INT TERM
total=$((LAST - FIRST + 1))
start="$FIRST"
for i in $(seq 0 $((ROBOTS - 1))); do
    n=$(((total - (start - FIRST) + ROBOTS - i - 1) / (ROBOTS - i)))  # the rest shared out evenly
    ((n > 0)) || continue
    name="eval_$(basename "$OUT")_${i}"
    names+=("$name")
    LOG_DIR="$OUT/sim_${i}/logs" "${WS_DIR}/docker/sim/eval.sh" --gpu $((i % GPUS)) --name "$name" "$MODEL" \
        --seeds "${start}-$((start + n - 1))" --out "$OUT/sim_${i}.jsonl" "${EVAL_ARGS[@]}" > "$OUT/sim_${i}.log" 2>&1 &
    pids+=($!)
    start=$((start + n))
done
wait_fleet "${pids[@]}" && status=0 || status=$?

cat "$OUT"/sim_*.jsonl > "$OUT/eval.jsonl" 2> /dev/null || true
python3 - "$OUT/eval.jsonl" "$total" <<'PY'
import json, sys
rows = [json.loads(line) for line in open(sys.argv[1]) if line.strip()]
ok = sum(bool(r['success']) for r in rows)
print(f'{ok}/{len(rows)} succeeded ({len(rows)} of {sys.argv[2]} seeds scored)')
PY
# Inference latency, from the policy servers' periodic p50 lines: a policy slower than its chunks (a GPU
# shared with other work) starves, holds still, and the stall rule ends attempts that would have gone on,
# so a run whose median p50 exceeds LATENCY_MAX ms is marked starved in latency.json and not to be scored.
python3 - "$OUT" "${LATENCY_MAX:-250}" <<'PY'
import glob, json, re, statistics, sys
out, limit = sys.argv[1], float(sys.argv[2])
p50 = [float(m) for f in glob.glob(f'{out}/sim_*/logs/sim_stack/policy.log')
       for m in re.findall(r'inference p50 (\d+) ms', open(f, errors='replace').read())]
row = {'p50_median_ms': statistics.median(p50) if p50 else None, 'p50_max_ms': max(p50, default=None),
       'reports': len(p50), 'limit_ms': limit}
row['starved'] = row['p50_median_ms'] is not None and row['p50_median_ms'] > limit
json.dump(row, open(f'{out}/latency.json', 'w'))
print(f"inference p50 median {row['p50_median_ms']} ms, max {row['p50_max_ms']} ms over {len(p50)} reports"
      + (f'; STARVED (above {limit:.0f} ms): rerun on a free GPU' if row['starved'] else ''))
PY
((status == 0)) || { echo "a sim failed (exit ${status}); see ${OUT}/sim_*.log and sim_*/logs"; exit "$status"; }
echo "$(date -Is) done: ${OUT}"
