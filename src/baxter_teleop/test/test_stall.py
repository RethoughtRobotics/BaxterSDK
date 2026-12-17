import numpy as np

from baxter_teleop.safety import Stall


def test_an_arm_following_its_setpoint_is_not_stuck():
    assert not Stall().stuck(np.zeros(7), np.full(7, 0.05))


def test_an_arm_left_behind_its_setpoint_is_stuck():
    q = np.zeros(7)
    q[3] = 0.11
    assert Stall().stuck(np.zeros(7), q)


def test_a_collision_stop_is_stuck_before_any_gap_builds():
    stall = Stall()
    stall.collision = True
    assert stall.stuck(np.zeros(7), np.zeros(7))


def test_no_setpoint_is_not_stuck():
    assert not Stall().stuck(None, np.zeros(7))
