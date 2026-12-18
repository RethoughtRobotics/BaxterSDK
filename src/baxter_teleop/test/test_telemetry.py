"""Teleop telemetry: kinesthetic correction flag and offset topics."""

import types

import numpy as np

from baxter_teleop.telemetry import Telemetry


class Node:
    def __init__(self):
        self.sent = {}

    def create_publisher(self, _type, topic, _qos):
        return types.SimpleNamespace(publish=lambda msg: self.sent.setdefault(topic, []).append(msg))

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))


def test_kinesthetic_correction_goes_out_on_its_topics():
    node = Node()
    Telemetry(node, 'left', []).kinesthetic(True, np.arange(6.0))
    assert [m.data for m in node.sent['/kinesthetic/left/active']] == [True]
    (msg,) = node.sent['/kinesthetic/left/offset']
    t = msg.twist
    assert [t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z] == list(range(6))
    assert msg.header.frame_id == 'base'
    assert set(node.sent) == {'/kinesthetic/left/active', '/kinesthetic/left/offset'}
