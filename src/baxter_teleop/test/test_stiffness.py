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
    return node, cuff, stream, s, lambda q: joints(types.SimpleNamespace(name=names, actual_position=list(q)))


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
    _, cuff, _, s, measure = cuff_stiffness()
    plan, arm = np.zeros(7), np.full(7, 0.3)
    measure(arm)
    assert not s(DT, plan)[0].any()
    cuff.squeezed = False
    offset = s(DT, plan)[0]
    assert np.allclose(offset, arm, atol=GLIDE_RATE * DT)
    for _ in range(round(1.5 / DT)):
        previous, offset = offset, s(DT, plan)[0]
        assert np.all(np.abs(offset - previous) <= GLIDE_RATE * DT + 1e-12)
    assert offset[0] == pytest.approx(0.3 * np.exp(-1), abs=0.01)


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
