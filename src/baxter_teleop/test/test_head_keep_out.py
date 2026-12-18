"""The head keep-out: a played plan may leave or skirt the sphere around Baxter's head, never go deeper."""

import numpy as np

from baxter_teleop.kinematics import ArmKinematics
from baxter_teleop.outputs.replay_stream import ReplayStream
from baxter_teleop.replay import Trajectory
from baxter_teleop.safety import HeadKeepOut, RobotCollisionGuard

HOME = np.array([-0.1124, -1.0097, -1.1317, 1.9033, 0.5854, 1.0585, -0.7055])


def test_home_is_clear_of_the_head():
    assert HeadKeepOut(ArmKinematics('left')).clearance(HOME) > 0.1


def test_a_step_may_leave_the_sphere_but_never_go_deeper():
    kinematics = ArmKinematics('left')
    tcp = kinematics.points(HOME)[2]
    guard = HeadKeepOut(kinematics, center=tcp + [0.0, 0.0, 0.1], radius=0.15)  # the TCP 5 cm inside
    deeper, out = HOME.copy(), HOME.copy()
    deeper[3] -= 0.05  # the elbow bends: the TCP rises toward the centre
    out[3] += 0.3
    assert guard.clearance(deeper) < guard.clearance(HOME) < 0
    assert not guard.allows(HOME, deeper)
    assert guard.allows(HOME, out) and guard.allows(deeper, HOME)


def test_the_stream_holds_where_a_plan_would_go_deeper():
    kinematics = ArmKinematics('left')
    sent, clock = [], [0.0]
    stream = ReplayStream(sent.append, lambda: clock[0])
    toward = HOME.copy()
    toward[3] -= 0.5
    stream.play(Trajectory(np.array([0.0, 2.0]), np.vstack([HOME, toward])), 0.0)
    stream.tick()
    tcp = kinematics.points(sent[-1].position)[2]
    stream.guard = HeadKeepOut(kinematics, center=tcp + [0.0, 0.0, 0.1], radius=0.1)  # its edge right here
    for k in range(1, 40):
        clock[0] = 0.01 * k
        stream.tick()
    assert np.allclose(sent[-1].position, sent[1].position) and not np.any(sent[-1].velocity)


def test_robot_collision_guard_allows_untuck_and_blocks_head():
    from scipy.spatial.transform import Rotation

    from baxter_teleop.tcp_ik import solve

    kin = ArmKinematics('left')
    guard = RobotCollisionGuard('left')
    assert guard.allows(None, HOME)

    near_head, _ = solve(kin, HOME, np.array([0.25, 0.10, 0.68]), Rotation.from_euler('xyz', [np.pi, 0, 0]))
    assert not guard.allows(HOME, near_head)
    assert guard.allows(near_head, HOME)  # retreating is always allowed

    # Folding elbow tightly back toward shoulder spring housing & torso is blocked
    folded = HOME.copy()
    folded[1], folded[3] = 0.0, 2.6
    assert not guard.allows(HOME, folded)


def test_robot_collision_guard_blocks_arm_collision_and_exempts_w2_down():
    from scipy.spatial.transform import Rotation

    from baxter_teleop.tcp_ik import solve

    left_kin = ArmKinematics('left')
    right_kin = ArmKinematics('right')
    guard = RobotCollisionGuard('left')

    # Bring left wrist/gripper straight into right lower_forearm -> blocked (w2-down still checks non-w2 links)
    q_r_arm = HOME * np.array([-1, 1, -1, 1, -1, 1, -1])
    right_forearm_pos = right_kin.points(q_r_arm)[1]  # near right wrist/forearm junction
    q_l_hit, _ = solve(
        left_kin, HOME, right_forearm_pos + np.array([0.0, 0.0, 0.05]), Rotation.from_euler('xyz', [np.pi, 0, 0])
    )
    guard.set_other_arm(q_r_arm)
    assert not guard.allows(HOME, q_l_hit)

    # Bring both wrists/grippers (w2 down) inward close together while forearms remain apart -> exempt!
    q_r_tip, _ = solve(
        right_kin,
        HOME * np.array([-1, 1, -1, 1, -1, 1, -1]),
        np.array([0.65, -0.02, 0.25]),
        Rotation.from_euler('xyz', [-np.pi / 2, 0, 0]),
    )
    q_l_tip, _ = solve(left_kin, HOME, np.array([0.65, 0.02, 0.25]), Rotation.from_euler('xyz', [np.pi / 2, 0, 0]))
    guard.set_other_arm(q_r_tip)
    assert guard.allows(HOME, q_l_tip)


def test_robot_collision_guard_projects_inward_motion_and_lets_retreat_pass():
    from scipy.spatial.transform import Rotation

    from baxter_teleop.tcp_ik import solve

    kin = ArmKinematics('left')
    guard = RobotCollisionGuard('left')
    near_head, _ = solve(kin, HOME, np.array([0.25, 0.10, 0.68]), Rotation.from_euler('xyz', [np.pi, 0, 0]))
    # Pushing deeper toward head gets projected so minimum distance does not drop
    inward = (near_head - HOME) * 2.0
    safe, pair = guard.project(near_head, inward, 0.01)
    assert pair is not None
    assert guard.min_distance(near_head + safe * 0.01) >= guard.min_distance(near_head) - 1e-4
    # Pulling outward away from head passes unclipped or increases clearance immediately
    outward = (HOME - near_head) * 2.0
    safe_out, _ = guard.project(near_head, outward, 0.01)
    assert guard.min_distance(near_head + safe_out * 0.01) > guard.min_distance(near_head)


def test_vr_target_clamp_lead_prevents_goal_windup_at_wall():
    from baxter_teleop.inputs.vr import VRTarget

    target = VRTarget.__new__(VRTarget)
    target.linear_frame = 'base'
    target.goal = (np.array([0.50, 0.0, 0.50]), None)
    target.reference = (np.array([0.30, 0.0, 0.50]), None, np.zeros(3), None)
    target.clamp_lead(np.array([0.30, 0.0, 0.50]), max_lead=0.03)
    p0_new = target.reference[0]
    assert np.allclose(p0_new, [0.13, 0.0, 0.50], atol=1e-6)  # 0.20 m lead pulled to 0.03 m ahead of tcp


def test_robot_collision_guard_tangent_and_retreat_performance():
    import time

    from baxter_teleop.kinematics import ArmKinematics

    guard = RobotCollisionGuard('left')
    kin = ArmKinematics('left')
    q = np.array([0.08, -1.0, -1.19, 1.94, 0.67, 1.03, -0.50], dtype=float)
    vr_pos, _ = kin.tcp(q)
    dt = 0.01
    t0 = time.perf_counter()
    for step in range(150):
        vr_pos = vr_pos + np.array([-0.004, -0.008, 0.004] if step < 75 else [0.004, 0.008, -0.004])
        p_fk, _ = kin.tcp(q)
        twist = np.concatenate([np.clip(6.0 * (vr_pos - p_fk), -2.0, 2.0), np.zeros(3)])
        J = kin.jacobian(q)
        qdot = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), twist)
        qdot_safe, pair = guard.project(q, qdot, dt)
        if pair is not None:
            delta = vr_pos - p_fk
            dist = float(np.linalg.norm(delta))
            if dist > 0.03:
                vr_pos = p_fk + delta * (0.03 / dist)
        q_next = q + qdot_safe * dt
        assert guard.allows(q, q_next), f'allows() stalled tangent/retreat at step {step}'
        q = q_next
        if step == 74:
            p_turn = kin.tcp(q)[0].copy()
        if step == 85:
            assert kin.tcp(q)[0][1] > p_turn[1] + 0.01
    assert (time.perf_counter() - t0) < 1.0


def test_synchronized_tuck_ramp_clears_head_and_screen():
    import pinocchio as pin

    from baxter_interface import settings
    from baxter_interface.limb import step_joint_positions

    for arm in ('left', 'right'):
        guard = RobotCollisionGuard(arm)
        untuck = np.array(settings.UNTUCK_POSITIONS[arm])
        tuck = np.array(
            [-1.0, -2.07, 3.0, 2.55, 0.0, 0.01, 0.0] if arm == 'left' else [1.0, -2.07, -3.0, 2.55, 0.0, 0.01, 0.0],
        )
        guard.set_other_arm(settings.UNTUCK_POSITIONS['right' if arm == 'left' else 'left'])
        head_pairs = [
            idx
            for idx, cp in enumerate(guard._geom.collisionPairs)
            if any(
                k in (guard._geom.geometryObjects[cp.first].name, guard._geom.geometryObjects[cp.second].name)
                for k in ('head_0', 'screen_0')
            )
            and not any(
                k in (guard._geom.geometryObjects[cp.first].name, guard._geom.geometryObjects[cp.second].name)
                for k in ('collision_head_link_1_0', 'collision_head_link_2_0')
            )
        ]
        cmd = {str(i): float(untuck[i]) for i in range(7)}
        vel = {str(i): 0.0 for i in range(7)}
        tgt = {str(i): float(tuck[i]) for i in range(7)}
        for _ in range(500):
            step_joint_positions(cmd, vel, tgt, dict(cmd), 0.02, max_vel=0.5, max_acc=1.0, max_lead=0.15)
            q = np.array([cmd[str(i)] for i in range(7)])
            pin.updateGeometryPlacements(guard._model, guard._data, guard._geom, guard._gdata, guard._full_q(q))
            min_head = min(float(pin.computeDistance(guard._geom, guard._gdata, i).min_distance) for i in head_pairs)
            assert min_head > 0.03


def test_repulsive_torque_is_zero_when_clear_and_pushes_outward_near_collision():
    from scipy.spatial.transform import Rotation

    from baxter_teleop.tcp_ik import solve

    kin = ArmKinematics('left')
    guard = RobotCollisionGuard('left')

    tau_clear, pair_clear = guard.repulsive_torque(HOME, np.zeros(7))
    assert pair_clear is None and not np.any(tau_clear)

    near_head, _ = solve(kin, HOME, np.array([0.25, 0.10, 0.68]), Rotation.from_euler('xyz', [np.pi, 0, 0]))
    tau, pair = guard.repulsive_torque(near_head, np.zeros(7))
    assert pair is not None
    assert np.all(np.abs(tau) <= RobotCollisionGuard.WALL_TORQUE_LIMIT + 1e-9)

    step = 0.01 * (tau / np.linalg.norm(tau))
    assert guard.min_distance(near_head + step) > guard.min_distance(near_head)

    inward = -0.5 * (tau / np.linalg.norm(tau))
    tau_damped, _ = guard.repulsive_torque(near_head, inward)
    assert np.linalg.norm(tau_damped) >= np.linalg.norm(tau)
