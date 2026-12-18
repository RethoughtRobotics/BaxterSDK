"""Core PlanTarget and ReplayStream invariants: TCP fidelity, staleness, and velocity continuity."""

import types

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from scipy.spatial.transform import Rotation

from baxter_teleop.inputs.plan import PlanTarget
from baxter_teleop.kinematics import ArmKinematics
from baxter_teleop.outputs.replay_stream import ReplayStream
from baxter_teleop.replay import Trajectory

HOME = np.array([-0.1124, -1.0097, -1.1317, 1.9033, 0.5854, 1.0585, -0.7055])


def _joints(t):
    return HOME + 0.2 * np.sin(np.outer(t, np.arange(1, 8) / 4.0))


def _node(clock):
    subs = {}
    node = types.SimpleNamespace(
        create_subscription=lambda kind, topic, cb, qos: subs.setdefault(topic, cb),
        get_logger=lambda: types.SimpleNamespace(warn=lambda text: None),
        get_clock=lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=int(clock[0] * 1e9))),
    )
    return node, subs


def _plan_msg(kinematics, t, origin=None):
    origin = t[0] if origin is None else origin
    msg = Path()
    for tk, q in zip(t, _joints(t - origin)):
        p, R = kinematics.tcp(q)
        pose = PoseStamped()
        pose.header.stamp.sec, pose.header.stamp.nanosec = int(tk), int(round((tk % 1) * 1e9))
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, p)
        o = pose.pose.orientation
        o.x, o.y, o.z, o.w = map(float, Rotation.from_matrix(R).as_quat())
        msg.poses.append(pose)
    return msg


def test_replay_stream_samples_trajectory_and_stops():
    sent, clock = [], [100.0]
    stream = ReplayStream(sent.append, lambda: clock[0])
    t = np.linspace(0.0, 1.0, 26)
    trajectory = Trajectory(t, _joints(t))
    stream.play(trajectory, 99.5)
    sp = stream.tick()
    q, qd, qdd = trajectory(0.5)
    np.testing.assert_allclose(sp.position, q)
    np.testing.assert_allclose(sp.velocity, qd)
    np.testing.assert_allclose(sp.acceleration, qdd)
    stream.stop()
    assert stream.tick() is None and stream.position is None


def test_plan_converts_tcp_path_and_holds_when_stale_or_reset():
    clock = [10.0]
    node, subs = _node(clock)
    kinematics = ArmKinematics('left')
    target = PlanTarget(node, '/policy/left/path', kinematics)
    t = 10.0 + 0.04 * np.arange(17)
    subs['/policy/left/path'](_plan_msg(kinematics, t))
    trajectory, t0 = target.plan(HOME, None)
    assert t0 == 10.0 and target._moving
    q, _, _ = trajectory(0.32)
    planned = kinematics.tcp(_joints(np.array([0.32]))[0])[0]
    np.testing.assert_allclose(kinematics.tcp(q)[0], planned, atol=1e-3)

    clock[0] = 11.0
    assert target.plan(HOME, None) is None and not target._moving
    clock[0] = 10.1
    target.reset()
    assert target.plan(HOME, None) is None


def test_consecutive_plans_switch_without_velocity_jump():
    clock = [10.0]
    node, subs = _node(clock)
    kinematics = ArmKinematics('left')
    target = PlanTarget(node, '/policy/left/path', kinematics)
    subs['/policy/left/path'](_plan_msg(kinematics, 10.0 + 0.04 * np.arange(17)))
    clock[0] = 10.04
    old, old_t0 = target.plan(HOME, None)
    q_now = old(10.04 - old_t0)[0]
    subs['/policy/left/path'](_plan_msg(kinematics, 10.04 + 0.04 * np.arange(17), origin=10.0))
    new, new_t0 = target.plan(HOME, q_now)
    np.testing.assert_allclose(new(10.06 - new_t0)[1], old(10.06 - old_t0)[1], atol=0.02)


def test_plan_anchors_blend_to_post_ik_clock(monkeypatch):
    import baxter_teleop.inputs.plan as plan_mod

    clock = [10.0]
    node, subs = _node(clock)
    kinematics = ArmKinematics('left')
    target = PlanTarget(node, '/policy/left/path', kinematics)
    subs['/policy/left/path'](_plan_msg(kinematics, 10.0 + 0.04 * np.arange(17)))
    old, old_t0 = target.plan(HOME, None)

    orig = plan_mod.joints_along

    def slow_ik(*args, **kwargs):
        out = orig(*args, **kwargs)
        clock[0] += 0.25  # simulate slow IK while the stream kept advancing
        return out

    monkeypatch.setattr(plan_mod, 'joints_along', slow_ik)
    clock[0] = 10.04
    subs['/policy/left/path'](_plan_msg(kinematics, 10.04 + 0.04 * np.arange(17), origin=10.0))
    new, new_t0 = target.plan(HOME, old(10.04 - old_t0)[0])
    # At the post-IK clock (10.29), the new curve must match old(10.29), not jump back to old(10.04).
    np.testing.assert_allclose(new(clock[0] - new_t0)[0], old(clock[0] - old_t0)[0], atol=1e-6)


def test_async_plan_solves_without_blocking_and_respects_reset():
    import time

    clock = [10.0]
    node, subs = _node(clock)
    kinematics = ArmKinematics('left')
    target = PlanTarget(node, '/policy/left/path', kinematics, async_solve=True)
    try:
        subs['/policy/left/path'](_plan_msg(kinematics, 10.0 + 0.04 * np.arange(17)))
        deadline = time.monotonic() + 2.0
        result = None
        while result is None and time.monotonic() < deadline:
            result = target.plan(HOME, None)
            time.sleep(0.005)
        assert result is not None and target._moving
        target.reset()
        assert target.plan(HOME, None) is None
    finally:
        target.close()
