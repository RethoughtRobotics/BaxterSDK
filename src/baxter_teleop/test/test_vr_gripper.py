"""The trigger sets the gripper opening: continuously by default, fully open or closed with binary B."""

from types import SimpleNamespace

import pytest

from baxter_teleop.inputs.vr import VRController


class Node:
    """Records subscriptions by topic."""

    def __init__(self):
        self.callbacks = {}

    def create_subscription(self, msg_type, topic, callback, qos):
        self.callbacks[topic] = callback


def openings(values, binary, hold=0.0):
    """The opening commanded after each trigger value (None: nothing new to send)."""
    node = Node()
    controller = VRController(node, '/policy/left/trigger', None, binary=binary)
    controller.smoothing, controller.min_period = 1e-9, 0.0  # each value's goal is sent at once
    controller.HOLD = hold
    result = []
    for value in values:
        node.callbacks['/policy/left/trigger'](SimpleNamespace(data=value))
        opening = controller.gripper_opening()
        result.append(None if opening is None else round(opening))
    return result


def gripper(values, binary):
    """The gripper's state after each value: 'open' or 'closed', following the commands sent."""
    state, states = None, []
    for opening in openings(values, binary):
        if opening is not None:
            state = 'closed' if opening == 0 else 'open'
        states.append(state)
    return states


@pytest.mark.parametrize('value, expected', [(0.0, 100), (0.3, 70), (0.7, 30), (1.0, 0)])
def test_the_opening_follows_the_trigger_by_default(value, expected):
    assert openings([value], binary=None) == [expected]


def test_open_at_or_below_b_closed_at_or_above_1_minus_b_and_held_between():
    values = [0.0, 0.5, 0.69, 0.7, 0.5, 0.31, 0.3, 0.5, 1.0]
    expected = ['open', 'open', 'open', 'closed', 'closed', 'closed', 'open', 'open', 'closed']
    assert gripper(values, binary=0.3) == expected


def test_a_value_held_between_never_flickers():
    values = [1.0] + [0.5] * 20
    assert set(gripper(values, binary=0.3)) == {'closed'}


def test_it_starts_from_the_first_value():
    assert gripper([1.0], binary=0.3) == ['closed']
    assert gripper([0.0], binary=0.3) == ['open']
    assert gripper([0.6], binary=0.3) == ['closed']


def test_b_one_half_is_one_line_at_half_way():
    assert gripper([0.0, 0.49, 0.5, 0.51, 0.49], binary=0.5) == ['open', 'open', 'closed', 'closed', 'open']


def test_binary_sends_one_unfiltered_command_per_switch():
    node = Node()
    controller = VRController(node, '/policy/left/trigger', None, binary=0.3)  # default smoothing
    controller.HOLD = 0.0
    sent = []
    for value in [0.0] * 5 + [1.0] * 10 + [0.0] * 10:
        node.callbacks['/policy/left/trigger'](SimpleNamespace(data=value))
        opening = controller.gripper_opening()
        if opening is not None:
            sent.append(round(opening))
    assert sent == [100, 0, 100]


def test_binary_keeps_each_state_for_hold(monkeypatch):
    import baxter_teleop.inputs.vr as vr

    now = [0.0]
    monkeypatch.setattr(vr.time, 'monotonic', lambda: now[0])
    node = Node()
    controller = VRController(node, '/policy/left/trigger', None, binary=0.3)
    sent = []
    for t, value in [(0.0, 0.0), (0.02, 1.0), (0.04, 0.0), (0.06, 1.0), (0.09, 1.0), (0.12, 1.0), (0.14, 0.0)]:
        now[0] = t
        node.callbacks['/policy/left/trigger'](SimpleNamespace(data=value))
        opening = controller.gripper_opening()
        sent.append(None if opening is None else round(opening))
    # opened at 0; the flips at 0.02 to 0.09 come within HOLD and are ignored; closed at 0.12; held at 0.14
    assert sent == [100, None, None, None, None, 0, None]
