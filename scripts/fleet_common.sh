#!/bin/bash
# Shared helpers for fleet simulation scripts (sim_fleet.sh, sim_correct_fleet.sh).

# Wait for all PIDs in "$@" and return the last non-zero exit code, if any.
wait_fleet() {
    local status=0 p
    for p in "$@"; do
        wait "$p" || status=$?
    done
    return "$status"
}

# Symlink each robot's episode_* directories sequentially into OUT/merged/NAME
# and populate MERGED_DIR and MERGED_COUNT.
merge_fleet_sessions() {
    local out="$1" name="$2" sessions episodes d e k=0
    MERGED_DIR="${out}/merged/${name}"
    rm -rf "${out}/merged"
    mkdir -p "${MERGED_DIR}"
    mapfile -t sessions < <(find "$out" -mindepth 3 -maxdepth 3 -path "${out}/robot_*/sessions/${name}" | sort -V)
    for d in "${sessions[@]}"; do
        [[ -f "${MERGED_DIR}/baxter.yaml" ]] || cp "$d/baxter.yaml" "${MERGED_DIR}/"
        mapfile -t episodes < <(find "$d" -mindepth 1 -maxdepth 1 -name 'episode_*' | sort -V)
        for e in "${episodes[@]}"; do
            ln -s "$e" "${MERGED_DIR}/$(printf 'episode_%03d' "$k")"
            k=$((k + 1))
        done
    done
    MERGED_COUNT="$k"
    echo "merged ${k} episodes -> ${MERGED_DIR}"
}
