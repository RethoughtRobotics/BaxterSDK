#!/bin/bash
# Score Hub checkpoints in the sim as they appear: for each model repo in order, wait until it exists,
# download it, and run scripts/sim_eval_fleet.sh on each region's seeds. Results go to
# OUT/<model>/<region>/eval.jsonl; a summary table is printed after every model and kept in OUT/summary.txt.
# Meant to run unattended (sim_server.sh starts it in tmux) while the models are still training elsewhere.
# Usage: scripts/sim_eval_hub.sh OUT [--regions ood,id] [--seeds 1000-1049] [--poll 300] [fleet args] -- REPO...
#   OUT        results; checkpoints are downloaded to OUT/models
#   --regions  regions scored per model, in this order (default ood,id)
#   --poll     s between Hub checks for a model not pushed yet (default 300)
# Other args before -- go to sim_eval_fleet.sh (--robots, --gpus, ...).

if [[ " $* " =~ \ (-h|--help)\  ]]; then sed -n '2,/^$/{/^#/s/^# \{0,1\}//p}' "$0"; exit 0; fi
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$(realpath -ms "${SCRIPT_DIR}/../../rethought_ai/.venv/bin/python")"  # has huggingface_hub; -s keeps the venv symlink, whose target is the system Python
OUT="$(realpath -m "$1")"
shift
REGIONS=ood,id SEEDS=1000-1049 POLL=300 FLEET_ARGS=()
while (($#)) && [[ "$1" != -- ]]; do
    case "$1" in
        --regions) REGIONS="$2"; shift 2 ;;
        --seeds) SEEDS="$2"; shift 2 ;;
        --poll) POLL="$2"; shift 2 ;;
        *) FLEET_ARGS+=("$1"); shift ;;
    esac
done
[[ "${1:-}" == -- ]] && shift
(($#)) || { echo "no model repos given (after --)" >&2; exit 2; }
mkdir -p "$OUT/models"

summary() {
    python3 - "$OUT" <<'PY' | tee "$OUT/summary.txt"
import json, sys
from pathlib import Path
out = Path(sys.argv[1])
print(f'{"model":72s} {"region":6s} success  p50 ms')
for f in sorted(out.glob('*/*/eval.jsonl')):
    rows = [json.loads(line) for line in open(f) if line.strip()]
    ok = sum(bool(r['success']) for r in rows)
    lat = json.loads((f.parent / 'latency.json').read_text()) if (f.parent / 'latency.json').exists() else {}
    p50 = '' if lat.get('p50_median_ms') is None else f"{lat['p50_median_ms']:.0f}"
    print(f'{f.parent.parent.name:72s} {f.parent.name:6s} {f"{ok}/{len(rows)}":8s} {p50:>6s}'
          + ('  STARVED' if lat.get('starved') else ''))
PY
}

for repo in "$@"; do
    name="${repo##*/}"
    until "$PY" -c "import sys; from huggingface_hub import HfApi; sys.exit(0 if HfApi().repo_exists(sys.argv[1]) and \
            any(s.rfilename == 'model.safetensors' for s in HfApi().model_info(sys.argv[1]).siblings) else 1)" "$repo"; do
        echo "$(date -Is) waiting for ${repo}"
        sleep "$POLL"
    done
    model="$("$PY" -c "import sys; from huggingface_hub import snapshot_download as s; \
        print(s(sys.argv[1], local_dir=sys.argv[2]))" "$repo" "$OUT/models/$name")"
    for region in ${REGIONS//,/ }; do
        MOUNT="$OUT" "${SCRIPT_DIR}/sim_eval_fleet.sh" "$model" "$OUT/$name/$region" --seeds "$SEEDS" \
            --region "$region" "${FLEET_ARGS[@]}" || echo "$(date -Is) ${name} ${region}: evaluation failed (exit $?)"
    done
    summary
done
echo "$(date -Is) all models scored: ${OUT}/summary.txt"
