"""Frozen evaluation sets (datagen/frozen.py) and how evaluate.py picks its attempts from one."""

import json

import numpy as np
import pytest

from baxter_mujoco import scenes
from baxter_mujoco.datagen.cup import CupTask


def test_frozen_rows_are_the_seeds_first_draws_in_the_region():
    from baxter_mujoco.datagen.frozen import freeze
    from baxter_mujoco.datagen.generate import conditions

    meta, rows = freeze('cup', 'ood', [20000, 20001, 20002])
    assert [r['seed'] for r in rows] == [20000, 20001, 20002]
    for row in rows:
        layout, lighting = next(conditions(CupTask('ood'), row['seed']))
        assert row['layout'] == pytest.approx(layout) and row['lighting'] == pytest.approx(lighting)
    lo, hi = scenes.REGIONS['ood']
    assert all(lo <= r['layout'][0] <= hi for r in rows)
    assert meta['task'] == 'cup' and meta['region'] == 'ood' and meta['region_x'] == [lo, hi]
    assert meta['seeds'] == [20000, 20002] and meta['count'] == 3 and meta['randomize_lighting'] is True
    commit = meta['generator_commit']
    assert commit is None or (len(commit) == 40 and int(commit, 16) >= 0)
    assert meta['generator_dirty'] in (True, False, None)


def test_written_set_loads_back_and_is_never_rewritten(tmp_path):
    from baxter_mujoco.datagen.frozen import freeze, load, write

    meta, rows = freeze('cup', 'id', [10000, 10001])
    path = tmp_path / 'cup_id.jsonl'
    write(path, meta, rows)
    assert json.loads(path.read_text().splitlines()[0]) == {'meta': meta}
    assert load(path) == (meta, rows)
    with pytest.raises(FileExistsError):
        write(path, meta, rows)


def test_a_seeds_attempt_differs_between_regions():
    from baxter_mujoco.datagen.frozen import freeze

    (_, ood), (_, id_) = freeze('cup', 'ood', [7]), freeze('cup', 'id', [7])
    assert ood[0]['layout'] != id_[0]['layout']


@pytest.fixture
def frozen_ood(tmp_path):
    from baxter_mujoco.datagen.frozen import freeze, write

    meta, rows = freeze('cup', 'ood', list(range(20000, 20006)))
    write(tmp_path / 'cup_ood.jsonl', meta, rows)
    return tmp_path / 'cup_ood.jsonl', rows


def test_evaluate_runs_a_frozen_sets_attempts(frozen_ood):
    from baxter_mujoco.datagen.evaluate import plan_attempts

    path, rows = frozen_ood
    task, seeds, given, name = plan_attempts('cup', None, conditions_file=path)
    assert seeds == [r['seed'] for r in rows] and name == 'cup_ood.jsonl' and task.region == 'ood'
    assert given[20003] == (rows[3]['layout'], rows[3]['lighting'])
    _, first, _, _ = plan_attempts('cup', [20000, 20001], 'ood', path)  # a subset; the region agrees
    assert first == [20000, 20001]


def test_evaluate_refuses_a_set_that_does_not_match(frozen_ood):
    from baxter_mujoco.datagen.evaluate import plan_attempts

    path, _ = frozen_ood
    with pytest.raises(ValueError, match='holds region'):
        plan_attempts('cup', None, 'id', path)
    with pytest.raises(ValueError, match='not in'):
        plan_attempts('cup', [20000, 29999], None, path)


def test_evaluate_without_a_set_draws_in_the_region():
    from baxter_mujoco.datagen.evaluate import plan_attempts

    task, seeds, given, name = plan_attempts('cup', [5, 6], 'id')
    assert task.region == 'id' and seeds == [5, 6] and given is None and name is None
    assert task.sample(np.random.default_rng(5)) == CupTask('id').sample(np.random.default_rng(5))
    with pytest.raises(ValueError, match='required'):
        plan_attempts('cup', None)
