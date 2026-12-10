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


def openings(values, binary):
    """The opening commanded after each trigger value (None: nothing new to send)."""
    node = Node()
    controller = VRController(node, '/policy/left/trigger', None, binary=binary)
    controller.smoothing, controller.min_period = 1e-9, 0.0  # each value's goal is sent at once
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
