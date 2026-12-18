"""Core VRTarget invariants: motion scaling and swap_hands axis sign."""

import types

import numpy as np
import pytest
import yaml
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation

from baxter_teleop.inputs import vr

BASE = {
    'linear_frame': 'base',
    'linear_axes': ['+x', '+y', '+z'],
    'angular_axes': ['+x', '+y', '+z'],
    'linear_scale': [1.0, 1.0, 1.0],
    'angular_scale': [1.0, 1.0, 1.0],
    'linear_deadband': [0.0, 0.0, 0.0],
    'angular_deadband': [0.0, 0.0, 0.0],
    'smoothing': 0.0,
    'swap_hands': True,
}


def _stroke(tmp_path, monkeypatch, hand_move, hand_turn=(0, 0, 0), **cfg):
    clock = [0.0]
    monkeypatch.setattr(vr, 'time', types.SimpleNamespace(monotonic=lambda: clock[0]))
    path = tmp_path / 'vr.yaml'
    path.write_text(yaml.safe_dump({**BASE, **cfg}))
    node = types.SimpleNamespace(create_subscription=lambda *a, **k: None)
    target = vr.VRTarget(node, '', str(path), 1.0, 2.0, 5.0)
    tcp = np.array([0.6, -0.2, 0.1])

    def send(pos, rotvec=(0, 0, 0)):
        clock[0] += 0.004
        msg = PoseStamped()
        p, o = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z = pos
        o.x, o.y, o.z, o.w = Rotation.from_rotvec(rotvec).as_quat()
        target._on_target(msg)

    send((0, 0, 0))
    send((1e-6, 0, 0))
    target.twist(tcp, np.eye(3))
    for k in range(1, 11):
        send(np.asarray(hand_move) * k / 10, np.asarray(hand_turn) * k / 10)
    target.twist(tcp, np.eye(3))
    return target, target.goal, tcp


@pytest.mark.parametrize('scale', [1.0, 0.5])
def test_translation_scaled_and_rotation_unscaled(tmp_path, monkeypatch, scale):
    _, (goal_p, goal_r), tcp = _stroke(
        tmp_path, monkeypatch, (0.10, -0.04, 0.02), hand_turn=(0, 0, 0.3), motion_scale=scale
    )
    np.testing.assert_allclose(goal_p - tcp, scale * np.array([0.10, -0.04, 0.02]), atol=1e-6)
    np.testing.assert_allclose(goal_r.as_rotvec(), [0, 0, 0.3], atol=1e-6)


@pytest.mark.parametrize('swap,sign', [(True, [1, 1, 1]), (False, [-1, -1, 1])])
def test_swap_hands_controls_xy_sign_in_base_frame(tmp_path, monkeypatch, swap, sign):
    target, (goal_p, goal_r), tcp = _stroke(
        tmp_path, monkeypatch, (0.10, -0.04, 0.02), hand_turn=(0.1, 0.2, 0.3), swap_hands=swap
    )
    np.testing.assert_allclose(goal_p - tcp, np.multiply(sign, [0.10, -0.04, 0.02]), atol=1e-6)
    np.testing.assert_allclose(goal_r.as_rotvec(), np.multiply(sign, [0.1, 0.2, 0.3]), atol=1e-6)
    assert np.isclose(np.linalg.det(target.angular_axes), 1.0)
