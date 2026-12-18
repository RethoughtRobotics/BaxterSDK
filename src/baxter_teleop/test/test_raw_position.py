"""Core RawPositionOutput safety invariants: velocity tracking, staleness stop, max_lead, WhileHeld."""

import numpy as np

from baxter_teleop.outputs.raw_position import RawPositionOutput, WhileHeld
from baxter_teleop.outputs.setpoint import JointLimits, JointSetpointGenerator, Setpoint

DT = 0.005
VEL = np.array([1.2, 1.2, 1.2, 1.2, 3.2, 3.2, 3.2])
ACC = np.array([4.0, 4.0, 4.0, 4.0, 6.0, 6.0, 6.0])
LOW = np.array([-1.70168, -2.147, -3.05418, 0.35, -3.059, -1.5708, -3.059])
HIGH = np.array([1.70168, 1.047, 3.05418, 2.618, 3.059, 2.094, 3.059])
Q0 = np.array([0.08, -1.0, 1.19, 1.94, -0.67, 1.03, 0.5])


def _make(**kwargs):
    sent, now = [], [0.0]
    generator = JointSetpointGenerator(JointLimits(VEL, ACC, 10 * ACC, LOW, HIGH), DT)
    return RawPositionOutput(generator, sent.append, clock=lambda: now[0], **kwargs), sent, now


def _ticks(output, now, n):
    out = []
    for _ in range(n):
        now[0] += DT
        out.append(output.tick())
    return out


def test_tracks_velocity_and_decelerates_to_hold_when_stale():
    output, sent, now = _make(stale_after=0.1)
    target = np.array([0.3, -0.2, 0.1, 0.0, 0.5, -0.5, 0.2])
    for _ in range(60):
        output.command(target, sent[-1].position if sent else Q0)
        _ticks(output, now, 2)
    np.testing.assert_allclose(sent[-1].velocity, target, atol=1e-9)

    _ticks(output, now, 200)
    np.testing.assert_allclose(sent[-1].velocity, 0.0, atol=1e-9)
    held = sent[-1].position.copy()
    _ticks(output, now, 10)
    np.testing.assert_allclose(sent[-1].position, held)


def test_lead_backstop_bounds_setpoint_distance_from_blocked_arm():
    output, sent, now = _make(max_lead=0.1, stale_after=10.0)
    output.command(np.full(7, 1.0), Q0)
    _ticks(output, now, 200)
    assert np.all(np.abs(sent[-1].position - Q0) <= 0.1 + 1e-3)


def test_while_held_routes_cuff_to_torque_and_holds_on_release():
    free, held, cuff = [], [], {'held': False}
    arm = np.full(7, 0.3)
    send = WhileHeld(free.append, held.append, lambda: cuff['held'], lambda: arm)
    sp = Setpoint(np.zeros(7), np.zeros(7), np.zeros(7))

    send(sp)
    cuff['held'] = True
    send(sp)
    cuff['held'] = False
    send(sp)
    assert len(held) == 1
    assert len(free) == 2
    np.testing.assert_allclose(free[-1].position, arm)
    send.unlatch()
    send(sp)
    np.testing.assert_allclose(free[-1].position, sp.position)


def test_while_held_yields_to_collision_wall():
    class FakeTorque:
        def __init__(self):
            self.sent, self.releases = [], 0

        def __call__(self, sp):
            self.sent.append(sp)

        def release(self):
            self.releases += 1

    free, held, wall = [], FakeTorque(), {'active': False}
    send = WhileHeld(free.append, held, lambda: True, yield_to=lambda: wall['active'])
    sp = Setpoint(np.zeros(7), np.zeros(7), np.zeros(7))

    send(sp)
    assert len(held.sent) == 1 and held.releases == 0

    wall['active'] = True
    send(sp)
    assert len(held.sent) == 1 and held.releases == 1

    wall['active'] = False
    send(sp)
    assert len(held.sent) == 2


def test_while_held_unlatch_while_stopped_does_not_freeze_on_resume():
    free, held, cuff = [], [], {'held': True}
    arm = np.full(7, 0.3)
    send = WhileHeld(free.append, held.append, lambda: cuff['held'], lambda: arm)
    sp = Setpoint(np.full(7, 0.9), np.zeros(7), np.zeros(7))

    # Cuff held while streaming, then stream stops, cuff released, and unlatch() called before resume.
    send(sp)
    cuff['held'] = False
    send.unlatch()
    send(sp)
    assert len(free) == 1
    np.testing.assert_allclose(free[-1].position, sp.position)
