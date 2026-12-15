"""inputs/authority.py: one slider from a stiff arm to zero-g."""

import pytest

from baxter_teleop.inputs.authority import FLOOR, FULL, MAX_RAISE, MAX_SPEED, Authority

DT = 0.005


def run(authority, seconds, held=True, speed=0.0):
    for _ in range(int(seconds / DT)):
        out = authority.step(DT, held, speed)
    return out


@pytest.mark.parametrize('share', [0.0, 0.5, 0.9])
def test_held_the_slider_sets_the_stiffness(share):
    stiffness, zero_g = run(Authority(share), 0.1)
    assert stiffness == pytest.approx(FULL - (FULL - FLOOR) * share)
    assert not zero_g


def test_the_slider_at_its_top_is_baxters_zero_g_with_the_floor_stiffness_kept():
    assert run(Authority(1.0), 0.1) == (pytest.approx(FLOOR), True)


def test_an_unheld_cuff_leaves_the_arm_stiff_whatever_the_slider():
    assert run(Authority(1.0), 0.1, held=False) == (FULL, False)


def test_letting_go_stiffens_over_the_return_time():
    authority = Authority(1.0, return_time=3.0)
    run(authority, 0.1)
    stiffness, zero_g = authority.step(DT, False)
    assert not zero_g and stiffness == pytest.approx(FLOOR + (FULL - FLOOR) / 3.0 * DT)
    assert run(authority, 1.5, held=False)[0] < FULL
    assert run(authority, 1.6, held=False)[0] == FULL


def test_the_return_is_never_faster_than_max_raise():
    authority = Authority(1.0, return_time=0.01)
    run(authority, 0.1)
    assert authority.step(DT, False)[0] == pytest.approx(FLOOR + MAX_RAISE * DT)


def test_a_fast_joint_in_the_stiffness_band_stiffens_at_the_raise_limit():
    authority = Authority(0.9)
    run(authority, 0.1)
    stiffness, _ = authority.step(DT, True, MAX_SPEED + 0.1)
    assert authority.tripped
    assert stiffness == pytest.approx(FULL - (FULL - FLOOR) * 0.9 + (FULL - FLOOR) / authority.return_time * DT)


def test_a_fast_joint_in_zero_g_is_left_alone():
    authority = Authority(1.0)
    run(authority, 0.1)
    assert authority.step(DT, True, 5.0) == (pytest.approx(FLOOR), True)
