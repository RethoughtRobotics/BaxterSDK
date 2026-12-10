"""The trigger sets the gripper opening: continuously by default, fully open or closed with a binary swing."""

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


def test_a_small_swing_switches_on_a_light_pull_and_a_light_release():
    values = [0.0, 0.2, 0.3, 0.35, 0.1, 0.0]  # closes at a 0.3 rise; 0.35 to 0.1 is only 0.25, 0.35 to 0 opens
    assert gripper(values, binary=0.3) == ['open', 'open', 'closed', 'closed', 'closed', 'open']


def test_a_large_swing_needs_a_nearly_full_pull_and_release():
    values = [0.0, 0.5, 0.8, 0.9, 0.4, 0.1, 0.0]
    assert gripper(values, binary=0.9) == ['open', 'open', 'open', 'closed', 'closed', 'closed', 'open']


def test_a_value_held_between_never_flickers():
    values = [0.0, 0.5] + [0.5] * 20
    assert set(gripper(values, binary=0.3)[1:]) == {'closed'}


def test_it_starts_from_the_first_value():
    assert gripper([1.0], binary=0.3) == ['closed']
    assert gripper([0.0], binary=0.3) == ['open']
