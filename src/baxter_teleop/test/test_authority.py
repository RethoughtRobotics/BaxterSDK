"""inputs/authority.py: the graded authority law."""

import numpy as np
import pytest

from baxter_teleop.inputs.authority import DECAY, FLOOR, FULL, MAX_RAISE, MAX_SPEED, RISE, WRIST_SHARE, Authority

DT = 0.005


def run(authority, seconds, torque, held=True, joint=0, speed=0.0):
    push = np.zeros(7)
    push[joint] = torque
    for _ in range(int(seconds / DT)):
        a, stiffness = authority.step(DT, push, held, speed)
    return a, stiffness


def test_no_push_leaves_the_robot_in_charge():
    assert run(Authority(), 1.0, 0.0) == (0.0, FULL)


@pytest.mark.parametrize('torque', [1.0, 2.0, 3.0])
def test_authority_grows_with_the_push(torque):
    a, stiffness = run(Authority(full_torque=4.0), 3.0, torque)
    assert a == pytest.approx(torque / 4.0, rel=1e-3)
    assert stiffness == pytest.approx(FULL - (FULL - FLOOR) * torque / 4.0, rel=1e-3)


def test_a_wrist_twist_counts_at_its_own_scale():
    a, _ = run(Authority(full_torque=4.0), 3.0, 0.5 * WRIST_SHARE * 4.0, joint=5)
    assert a == pytest.approx(0.5, rel=1e-3)


def test_held_authority_stays_when_the_push_eases():
    """An arm that gives way needs less push: holding the cuff keeps what the hardest push took."""
    authority = Authority(full_torque=4.0)
    run(authority, 2.0, 3.0)
    a, _ = run(authority, 2.0, 0.5)
    assert a == pytest.approx(0.75, rel=1e-3)


def test_stiffness_never_goes_below_the_floor():
    assert run(Authority(), 2.0, 100.0)[1] == pytest.approx(FLOOR, rel=1e-6)


def test_an_unheld_cuff_gives_no_authority_whatever_the_torque():
    assert run(Authority(), 1.0, 20.0, held=False) == (0.0, FULL)


def test_authority_is_taken_fast_and_given_back_slowly():
    authority = Authority(full_torque=4.0)
    run(authority, 2.0, 4.0)
    a_taken = run(Authority(full_torque=4.0), RISE, 4.0)[0]
    a_left, _ = run(authority, DECAY, 0.0, held=False)
    assert a_taken == pytest.approx(1 - np.exp(-1), abs=0.02)
    assert a_left == pytest.approx(np.exp(-1), abs=0.02)


def test_stiffness_drops_at_once_and_rises_no_faster_than_max_raise():
    authority = Authority(full_torque=4.0)
    run(authority, 2.0, 40.0)
    assert authority.stiffness == pytest.approx(FLOOR, abs=0.5)
    authority.step(DT, np.zeros(7), False)
    assert authority.stiffness <= FLOOR + 0.5 + MAX_RAISE * DT


def test_a_fast_joint_takes_the_authority_away_at_once_and_stiffens_at_the_raise_limit():
    authority = Authority(full_torque=4.0)
    run(authority, 2.0, 40.0)
    a, stiffness = authority.step(DT, np.r_[40.0, np.zeros(6)], True, speed=MAX_SPEED + 0.1)
    assert authority.tripped and a == 0.0
    assert stiffness <= FLOOR + 0.5 + MAX_RAISE * DT
