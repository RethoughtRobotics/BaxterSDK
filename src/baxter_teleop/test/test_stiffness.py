"""inputs/stiffness.py: one slider from the arm stiff on the plan to Baxter's zero-g."""

import types

import numpy as np
import pytest
from test_steer import Node

from baxter_teleop.inputs.stiffness import FLOOR, FULL, GLIDE_RATE, MAX_RAISE, PERIOD, CuffStiffness, Glide

DT = 0.005
NS = '/robot/limb/left/'


def cuff_stiffness(share=0.5, squeezed=True):
    node = Node()
    cuff = types.SimpleNamespace(squeezed=squeezed)
    stream = types.SimpleNamespace(active=True)
    s = CuffStiffness(node, 'left', cuff, stream)
    s.share = share
    names = [f'left_{j}' for j in ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')]
    joints = node.subscribed[NS + 'gravity_compensation_torques']
    clock = {'t': 0.0}

    clock = {'t': 0.0}

    def measure(q, effort=np.zeros(7)):
        """One joint state 10 ms on: the arm at q, the spring carrying `effort` beyond the gravity model."""
        clock['t'] += 0.01
        sec = int(clock['t'])
        header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=sec, nanosec=round((clock['t'] - sec) * 1e9)))
        joints(
            types.SimpleNamespace(
                name=names,
                header=header,
                actual_position=list(q),
                actual_effort=list(effort),
                gravity_model_effort=[0.0] * 7,
            )
        )

    return node, cuff, stream, s, measure


def ticks(node, seconds):
    for _ in range(round(seconds / PERIOD)):
        node.timer()


@pytest.mark.parametrize('share', [0.0, 0.5, 0.99])
def test_held_the_slider_sets_baxters_stiffness_and_suppresses_its_zero_g(share):
    node, _, _, s, _ = cuff_stiffness(share)
    ticks(node, 1.0)
    assert s.stiffness == pytest.approx(FULL - (FULL - FLOOR) * share)
    assert s.live(np.zeros(7)) and NS + 'suppress_cuff_interaction' in node.published
    assert {NS + 'suppress_contact_safety', NS + 'suppress_collision_avoidance'} <= set(node.published)


def test_the_slider_at_its_top_leaves_the_squeeze_to_the_teleops_zero_g():
    node, _, _, s, _ = cuff_stiffness(1.0)
    ticks(node, 1.0)
    assert not s.live(np.zeros(7)) and s.stiffness == FULL and not node.published


def test_released_the_arm_stiffens_at_max_raise_and_stops_sending_at_full():
    node, cuff, _, s, _ = cuff_stiffness(1 - 1e-9)
    ticks(node, 1.0)
    cuff.squeezed = False
    node.timer()
    assert s.stiffness == pytest.approx(FLOOR + MAX_RAISE * PERIOD, abs=1e-6)
    ticks(node, (FULL - FLOOR) / MAX_RAISE + PERIOD)
    assert s.stiffness == FULL
    sent = len(node.published)
    node.timer()
    assert node.published[sent:] == [NS + 'suppress_cuff_interaction']


def test_held_the_setpoint_is_the_plan_released_it_starts_at_the_arm_and_glides_home():
    _, cuff, _, s, measure = cuff_stiffness(0.0)
    plan, arm = np.zeros(7), np.full(7, 0.3)
    measure(arm)
    assert np.allclose(s(DT, plan)[0], 0.0)  # no push: the plan itself
    cuff.squeezed = False
    offset = s(DT, plan)[0]
    assert np.allclose(offset, arm, atol=GLIDE_RATE * DT)
    for _ in range(round(1.5 / DT)):
        previous, offset = offset, s(DT, plan)[0]
        assert np.all(np.abs(offset - previous) <= GLIDE_RATE * DT + 1e-12)
    assert offset[0] == pytest.approx(0.3 * np.exp(-1), abs=0.01)


def held_push(share, effort, seconds=0.2):
    """The residual after holding the arm still and pushing with `effort` (the spring's torque) for `seconds`."""
    node, cuff, _, s, measure = cuff_stiffness(share, squeezed=False)
    for _ in range(50):
        measure(np.zeros(7))  # the tare settles on the unheld arm
    cuff.squeezed = True
    ticks(node, 1.0)  # K reaches the slider's value
    for _ in range(round(seconds / 0.01)):
        measure(np.zeros(7), effort)
        for _ in range(2):
            offset = s(DT, np.zeros(7))[0]
    return offset


def test_a_push_moves_the_setpoint_with_it_and_softer_moves_it_faster_for_the_same_time_constant():
    push = np.r_[-5.0, np.zeros(6)]  # the hand pushes s0 positive: the spring carries a negative torque
    stiff, soft = held_push(0.0, push), held_push(1 - 1e-9, push)
    assert stiff[0] > 0 and not stiff[1:].any()
    # D scales with K: the same torque moves the residual FULL / FLOOR times faster, so the time constant D / K holds
    assert soft[0] / stiff[0] == pytest.approx(FULL / FLOOR, rel=0.05)


def test_the_arm_moving_without_a_push_leaves_the_residual_alone():
    node, cuff, _, s, measure = cuff_stiffness(0.9, squeezed=False)
    for _ in range(50):
        measure(np.zeros(7))
    cuff.squeezed = True
    for k in range(50):
        measure(np.full(7, 0.01 * k))  # the arm moves, the torque does not change: no position feedback
        offset = s(DT, np.zeros(7))[0]
    assert not offset.any()


def test_letting_go_drops_the_residual_and_glides_from_the_arm():
    _, cuff, _, s, measure = cuff_stiffness(0.9)
    s.residual.offset[:] = 0.2
    measure(np.full(7, 0.25))
    s(DT, np.zeros(7))
    cuff.squeezed = False
    offset = s(DT, np.zeros(7))[0]
    assert not s.residual.offset.any() and np.allclose(offset, 0.25, atol=GLIDE_RATE * DT)


def test_the_correction_is_the_measured_tcp_held_and_the_setpoint_released():
    _, cuff, _, s, measure = cuff_stiffness()
    tcp = lambda q: (np.asarray(q[:3]), np.eye(3))  # noqa: E731
    assert not s.tcp_offset(tcp).any()
    measure(np.full(7, 0.2))
    s(DT, np.zeros(7))
    assert np.allclose(s.tcp_offset(tcp)[:3], 0.2)
    cuff.squeezed = False
    s(DT, np.zeros(7))
    assert np.allclose(s.tcp_offset(tcp)[:3], s.glide.offset[:3]) and s.tcp_offset(tcp)[:3].all()


def test_the_glide_alone_decays_with_return_time():
    glide = Glide()
    glide.seed(np.full(7, 0.1), np.zeros(7))
    for _ in range(round(2.0 / DT)):
        glide.step(DT, 2.0)
    assert glide.offset[0] == pytest.approx(0.1 * np.exp(-1), abs=0.005)


def test_held_the_arm_sees_only_one_minus_the_slider_of_the_policys_motion():
    _, _, _, s, measure = cuff_stiffness(0.9)
    measure(np.zeros(7))
    s(DT, np.zeros(7))  # the grab, the plan at 0
    plan = np.full(7, 0.5)  # the plan moves at once: the share holds from the grab, no ramp
    setpoint = plan + s(DT, plan)[0]
    assert np.allclose(setpoint, 0.1 * 0.5)


def test_a_slider_change_while_held_never_steps_the_setpoint():
    _, _, _, s, measure = cuff_stiffness(0.0)
    measure(np.zeros(7))
    plan = np.full(7, 0.5)
    s(DT, np.zeros(7))  # grabbed with the plan at 0
    previous = plan + s(DT, plan)[0]
    s.share = 1 - 1e-9
    for _ in range(50):
        setpoint = plan + s(DT, plan)[0]
        assert np.all(np.abs(setpoint - previous) <= 0.5 * 1.0 * DT + 1e-9)
        previous = setpoint
