"""The trigger sets the gripper opening: continuously by default, fully open or closed with binary."""

from types import SimpleNamespace

import pytest

from baxter_teleop.inputs.vr import VRController


class Node:
    """Records subscriptions by topic."""

    def __init__(self):
        self.callbacks = {}

    def create_subscription(self, msg_type, topic, callback, qos):
        self.callbacks[topic] = callback


def opening(value, binary):
    node = Node()
    controller = VRController(node, '/policy/left/trigger', None, binary=binary)
    node.callbacks['/policy/left/trigger'](SimpleNamespace(data=value))
    return controller.gripper_opening()


@pytest.mark.parametrize('value, expected', [(0.0, 100.0), (0.3, 70.0), (0.7, 30.0), (1.0, 0.0)])
def test_the_opening_follows_the_trigger_by_default(value, expected):
    assert opening(value, binary=False) == pytest.approx(expected)


@pytest.mark.parametrize('value, expected', [(0.0, 100.0), (0.29, 100.0), (0.3, 0.0), (0.7, 0.0), (1.0, 0.0)])
def test_binary_closes_fully_past_0_3_and_opens_fully_below(value, expected):
    assert opening(value, binary=True) == expected
