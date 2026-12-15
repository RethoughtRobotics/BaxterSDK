"""inputs/authority.py: the graded authority law."""

import numpy as np
import pytest

from baxter_teleop.inputs.authority import FULL, Authority

DT = 0.005


def run(authority, seconds, torque, held=True):
    push = np.zeros(7)
    push[0] = torque
    for _ in range(int(seconds / DT)):
        a, stiffness = authority.step(DT, push, held)
    return a, stiffness


def test_no_push_leaves_the_robot_in_charge():
    assert run(Authority(), 1.0, 0.0) == (0.0, FULL)


@pytest.mark.parametrize('torque', [2.0, 4.0, 6.0])
def test_authority_grows_with_the_push(torque):
    a, stiffness = run(Authority(full_torque=8.0), 2.0, torque)
    assert a == pytest.approx(torque / 8.0, rel=1e-3)
    assert stiffness == pytest.approx(FULL - 80.0 * torque / 8.0, rel=1e-3)


def test_stiffness_never_goes_below_the_floor():
    assert run(Authority(floor=20.0), 2.0, 100.0)[1] == pytest.approx(20.0, rel=1e-6)


def test_an_unheld_cuff_gives_no_authority_whatever_the_torque():
    assert run(Authority(), 1.0, 20.0, held=False) == (0.0, FULL)


def test_authority_is_taken_fast_and_given_back_slowly():
    authority = Authority(rise=0.1, decay=0.7)
    run(authority, 1.0, 8.0)
    a_taken = run(Authority(rise=0.1, decay=0.7), 0.1, 8.0)[0]
    a_left, _ = run(authority, 0.7, 0.0)
    assert a_taken == pytest.approx(1 - np.exp(-1), abs=0.02)
    assert a_left == pytest.approx(np.exp(-1), abs=0.02)


def test_stiffness_drops_at_once_and_rises_no_faster_than_max_raise():
    authority = Authority(max_raise=100.0, rise=1e-9, decay=1e-9)
    authority.step(DT, np.r_[8.0, np.zeros(6)], True)
    assert authority.stiffness == pytest.approx(20.0)  # lowering is immediate
    authority.step(DT, np.zeros(7), True)
    assert authority.stiffness == pytest.approx(20.0 + 100.0 * DT)  # a released at once still stiffens slowly
