"""Frozen evaluation sets: the seeded layouts and lightings written to a file once, so that every policy
compared on it meets exactly the same attempts, whatever later becomes of the generator.

    python -m baxter_mujoco.datagen.frozen --task cup --region ood --seeds 20000-20099 --out eval_sets/cup_ood.jsonl

The file is JSON lines: first {"meta": {...}} (the task, region, seeds, lighting mode, and the generator's
git commit with whether its files differed from that commit), then one {"seed", "layout", "lighting"}
per seed, each the seed's first draw (generate.conditions), as evaluate.py draws it without a file.
evaluate.py --conditions runs them; its --seeds then picks a subset (e.g. the first 50 of 200).
"""

import argparse
import datetime
import json
import subprocess
from pathlib import Path

from baxter_mujoco import scenes
from baxter_mujoco.datagen.generate import TASKS, conditions

# What decides a seed's layout and lighting: changed, the same seeds give other attempts.
GENERATOR_FILES = ('datagen/generate.py', 'datagen/task.py', 'datagen/cup.py', 'scenes.py', 'lab.toml')


def seed_list(text):
    """'1000-1049' or '500,503,510-519' to seeds, in order."""
    seeds = []
    for part in text.split(','):
        lo, _, hi = part.partition('-')
        seeds += range(int(lo), int(hi or lo) + 1)
    return seeds


def generator_commit():
    """(commit, dirty): the repository's HEAD and whether any generator file differs from it."""
    pkg = Path(__file__).resolve().parents[1]
    git = ['git', '-C', str(pkg)]
    try:
        commit = subprocess.run([*git, 'rev-parse', 'HEAD'], capture_output=True, text=True, check=True).stdout.strip()
        files = [str(pkg / f) for f in GENERATOR_FILES]
        changed = subprocess.run(
            [*git, 'status', '--porcelain', '--', *files], capture_output=True, text=True, check=True
        )
    except (OSError, subprocess.CalledProcessError):
        return None, None
    return commit, bool(changed.stdout.strip())


def freeze(task_name, region, seeds, randomize_lighting=True):
    """The (meta, rows) of a frozen set: each seed's first (layout, lighting), as evaluate.py draws it."""
    if region is not None and region not in scenes.REGIONS:
        raise ValueError(f'region {region!r}, expected one of {sorted(scenes.REGIONS)}')
    task = type(TASKS[task_name])(region)
    commit, dirty = generator_commit()
    meta = {
        'task': task_name,
        'region': region,
        'region_x': list(scenes.REGIONS[region]) if region else None,
        'seeds': [seeds[0], seeds[-1]] if seeds == list(range(seeds[0], seeds[-1] + 1)) else seeds,
        'count': len(seeds),
        'randomize_lighting': randomize_lighting,
        'generator_commit': commit,
        'generator_dirty': dirty,
        'created': datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
    }
    rows = []
    for seed in seeds:
        layout, lighting = next(conditions(task, seed, randomize_lighting))
        rows.append({'seed': seed, 'layout': [float(v) for v in layout], 'lighting': [float(v) for v in lighting]})
    return meta, rows


def write(path, meta, rows):
    path = Path(path)
    if path.exists():
        raise FileExistsError(f'{path} exists: a frozen set is never rewritten')
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w') as f:
        f.write(json.dumps({'meta': meta}) + '\n')
        for row in rows:
            f.write(json.dumps(row) + '\n')


def load(path):
    """(meta, rows) of a frozen set; a file without a meta line (generate.py --conditions) gives meta None."""
    lines = [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    meta = lines[0]['meta'] if lines and 'meta' in lines[0] else None
    rows = [r for r in lines if 'meta' not in r]
    seeds = [r.get('seed') for r in rows]
    if None in seeds or len(set(seeds)) != len(seeds):
        raise ValueError(f'{path}: every row needs its own seed')
    return meta, rows


def main():
    parser = argparse.ArgumentParser(description='Write a frozen evaluation set of seeded layouts')
    parser.add_argument('--task', choices=sorted(TASKS), required=True)
    parser.add_argument('--region', choices=sorted(scenes.REGIONS), help='default: anywhere on the table')
    parser.add_argument('--seeds', type=seed_list, required=True, help='e.g. 20000-20099')
    parser.add_argument('--out', required=True)
    parser.add_argument('--lab-lighting', action='store_true', help="the lab's lighting, not the seed's")
    args = parser.parse_args()
    meta, rows = freeze(args.task, args.region, args.seeds, not args.lab_lighting)
    if meta['generator_dirty']:
        print('WARNING: generator files differ from the recorded commit; commit them first to reproduce this set')
    write(args.out, meta, rows)
    print(f'{len(rows)} attempts to {args.out} (generator {meta["generator_commit"]})')


if __name__ == '__main__':
    main()
