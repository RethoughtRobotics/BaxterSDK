"""Unit tests for smooth joint position ramping in baxter_interface.limb."""

from baxter_interface.limb import step_joint_positions


def test_ramp_speed_independent_of_distance():
    """Verify peak velocity and initial acceleration do not scale with target distance."""
    dt = 0.01
    max_vel = 0.5
    max_acc = 1.2
    for distance in (0.1, 1.0, 3.0):
        cmd = {'left_s0': 0.0}
        vel = {'left_s0': 0.0}
        targets = {'left_s0': distance}
        speeds = []
        for _ in range(1000):
            measured = dict(cmd)
            step_joint_positions(cmd, vel, targets, measured, dt, max_vel=max_vel, max_acc=max_acc)
            speeds.append(abs(vel['left_s0']))
            if abs(cmd['left_s0'] - distance) < 1e-6:
                break
        assert abs(cmd['left_s0'] - distance) < 1e-6
        assert speeds[0] <= max_acc * dt + 1e-9
        assert max(speeds) <= max_vel + 1e-9


def test_ramp_clamps_lead_when_measured_lags():
    """Verify commanded position never runs beyond max_lead ahead of measured position."""
    cmd = {'left_s0': 0.0}
    vel = {'left_s0': 0.4}
    targets = {'left_s0': 2.0}
    measured = {'left_s0': 0.0}
    for _ in range(50):
        step_joint_positions(
            cmd,
            vel,
            targets,
            measured,
            0.02,
            max_vel=0.5,
            max_acc=1.0,
            max_lead=0.15,
        )
    assert abs(cmd['left_s0'] - 0.15) < 1e-9
    assert vel['left_s0'] == 0.0


def test_ramp_keeps_joints_synchronized_and_pauses_together():
    """Verify multi-joint ramps stay collinear and pause all joints if any lags."""
    cmd = {'s0': -0.08, 'e0': -1.19}
    vel = {'s0': 0.0, 'e0': 0.0}
    targets = {'s0': -1.0, 'e0': 3.0}
    ratios = []
    for _ in range(1200):
        measured = dict(cmd)
        step_joint_positions(cmd, vel, targets, measured, 0.02, max_vel=0.5, max_acc=1.0)
        e_s0 = abs(cmd['s0'] - (-0.08))
        e_e0 = abs(cmd['e0'] - (-1.19))
        if e_e0 > 1e-3:
            ratios.append(e_s0 / e_e0)
        if abs(cmd['e0'] - 3.0) < 1e-6:
            break
    expected = abs(-1.0 - (-0.08)) / abs(3.0 - (-1.19))
    assert abs(cmd['s0'] - (-1.0)) < 1e-6
    assert abs(cmd['e0'] - 3.0) < 1e-6
    assert all(abs(r - expected) < 1e-2 for r in ratios)

    # Holding e0 at measured=0.0 must prevent s0 from advancing ahead on the path.
    cmd2 = {'s0': 0.0, 'e0': 0.0}
    vel2 = {'s0': 0.0, 'e0': 0.0}
    for _ in range(50):
        step_joint_positions(
            cmd2,
            vel2,
            {'s0': -1.0, 'e0': 4.0},
            {'s0': cmd2['s0'], 'e0': 0.0},
            0.02,
            max_vel=0.5,
            max_acc=1.0,
            max_lead=0.15,
        )
    assert abs(cmd2['e0'] - 0.15) < 1e-9
    assert abs(cmd2['s0'] - (-0.0375)) < 1e-4
