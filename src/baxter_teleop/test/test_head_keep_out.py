"""The head keep-out: a played plan may leave or skirt the sphere around Baxter's head, never go deeper."""

import numpy as np

from baxter_teleop.kinematics import ArmKinematics
from baxter_teleop.outputs.replay_stream import ReplayStream
from baxter_teleop.replay import Trajectory
from baxter_teleop.safety import HeadKeepOut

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
