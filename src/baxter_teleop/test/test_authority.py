"""inputs/authority.py: one slider from a stiff arm to zero-g."""

import numpy as np
import pytest

from baxter_teleop.inputs.authority import FLOOR, FULL, GLIDE_RATE, MAX_RAISE, MAX_SPEED, Authority, Glide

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
    assert run(Authority(1.0, native_zero_g=True), 0.1) == (pytest.approx(FLOOR), True)


def test_an_unheld_cuff_leaves_the_arm_stiff_whatever_the_slider():
    assert run(Authority(1.0, native_zero_g=True), 0.1, held=False) == (FULL, False)


def test_letting_go_stiffens_at_max_raise():
    authority = Authority(1.0, native_zero_g=True)
    run(authority, 0.1)
    stiffness, zero_g = authority.step(DT, False)
    assert not zero_g and stiffness == pytest.approx(FLOOR + MAX_RAISE * DT)
    assert run(authority, (FULL - FLOOR) / MAX_RAISE + 0.01, held=False)[0] == FULL


def test_a_fast_joint_in_the_stiffness_band_stiffens_at_the_raise_limit():
    authority = Authority(0.9)
    run(authority, 0.1)
    stiffness, _ = authority.step(DT, True, MAX_SPEED + 0.1)
    assert authority.tripped
    assert stiffness == pytest.approx(FULL - (FULL - FLOOR) * 0.9 + MAX_RAISE * DT)


def test_a_fast_joint_in_zero_g_is_left_alone():
    authority = Authority(1.0, native_zero_g=True)
    run(authority, 0.1)
    assert authority.step(DT, True, 5.0) == (pytest.approx(FLOOR), True)


def test_the_glide_starts_at_the_arm_then_returns_home_smoothly():
    glide, plan, q = Glide(), np.zeros(7), np.full(7, 0.3)
    glide.seed(q, plan)
    assert np.allclose(glide.offset, 0.3)
    previous = glide.offset.copy()
    for _ in range(int(1.5 / DT)):
        offset = glide.step(DT, 1.5)
        assert np.all(np.abs(offset - previous) <= GLIDE_RATE * DT + 1e-12)
        previous = offset.copy()
    assert offset[0] == pytest.approx(0.3 * np.exp(-1), abs=0.01)


def test_a_paused_stream_sends_nothing_and_resumes_from_the_arm():
    from baxter_teleop.outputs.replay_stream import ReplayStream

    sent = []
    stream = ReplayStream(sent.append, lambda: 0.0)
    stream.play(lambda t: (np.zeros(7), np.zeros(7), np.zeros(7)), 0.0)
    stream.paused = True
    assert stream.tick() is None and not sent
    arm = np.full(7, 0.5)  # inside every joint limit
    stream.resume(arm)
    stream.offset = lambda dt, q: (arm - q, np.zeros(7))  # the glide seeded at the arm
    assert np.allclose(stream.tick().position, arm)


def test_by_default_the_slider_top_is_the_floor_stiffness_not_zero_g():
    stiffness, zero_g = run(Authority(1.0), 1.0)
    assert stiffness == FLOOR and not zero_g
