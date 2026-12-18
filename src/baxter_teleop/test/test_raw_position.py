"""RawPositionOutput (activation, staleness, lead backstop, thread) and JointCommandPublisher (messages)."""

import time

import numpy as np
import pytest

from baxter_teleop.outputs.raw_position import (
    JointCommandPublisher,
    Limiter,
    RawPositionOutput,
    TorqueTargetPublisher,
    WhileHeld,
)
from baxter_teleop.outputs.replay_stream import ReplayStream
from baxter_teleop.outputs.setpoint import JointLimits, JointSetpointGenerator, Setpoint
from baxter_teleop.replay import Trajectory

DT = 0.005
VEL = np.array([1.2, 1.2, 1.2, 1.2, 3.2, 3.2, 3.2])
ACC = np.array([4.0, 4.0, 4.0, 4.0, 6.0, 6.0, 6.0])
LOW = np.array([-1.70168, -2.147, -3.05418, 0.35, -3.059, -1.5708, -3.059])
HIGH = np.array([1.70168, 1.047, 3.05418, 2.618, 3.059, 2.094, 3.059])
Q0 = np.array([0.08, -1.0, 1.19, 1.94, -0.67, 1.03, 0.5])
NAMES = [f'right_{j}' for j in ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')]


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


def make(**kwargs):
    sent, clock = [], FakeClock()
    generator = JointSetpointGenerator(JointLimits(VEL, ACC, 10 * ACC, LOW, HIGH), DT)
    return RawPositionOutput(generator, sent.append, clock=clock, **kwargs), sent, clock


def ticks(output, clock, n):
    out = []
    for _ in range(n):
        clock.now += DT
        out.append(output.tick())
    return out


def test_inactive_sends_nothing():
    output, sent, clock = make()
    assert ticks(output, clock, 10) == [None] * 10
    assert sent == [] and not output.velocity.any()


def test_first_command_starts_at_rest_from_the_measured_arm():
    output, sent, clock = make()
    output.command(np.full(7, 0.5), Q0)
    first = ticks(output, clock, 1)[0]
    assert output.active and sent == [first]
    assert np.all(np.abs(first.position - Q0) < 1e-4)  # one jerk-limited step from rest
    assert np.all(first.velocity < 0.5)


def test_follows_the_commanded_velocity_while_commands_keep_coming():
    output, sent, clock = make()
    target = np.array([0.3, -0.2, 0.1, 0.0, 0.5, -0.5, 0.2])
    for _ in range(60):  # 0.6 s, a command every 2 ticks (the teleop is ~3.5 ticks per cycle)
        output.command(target, sent[-1].position if sent else Q0)
        ticks(output, clock, 2)
    np.testing.assert_allclose(sent[-1].velocity, target, atol=1e-9)


def test_position_is_the_streamed_setpoint_while_active_and_none_otherwise():
    output, sent, clock = make()
    assert output.position is None
    output.command(np.full(7, 0.5), Q0)
    ticks(output, clock, 10)
    np.testing.assert_allclose(output.position, sent[-1].position)
    output.stop()
    assert output.position is None


def test_stale_commands_decelerate_to_a_hold():
    output, sent, clock = make(stale_after=0.1)
    output.command(np.full(7, 0.5), Q0)
    ticks(output, clock, 10)  # 50 ms: still fresh
    assert sent[-1].velocity[0] > 0
    ticks(output, clock, 200)  # control loop stalled for 1 s
    np.testing.assert_allclose(sent[-1].velocity, 0.0, atol=1e-9)
    held = sent[-1].position.copy()
    ticks(output, clock, 10)
    np.testing.assert_allclose(sent[-1].position, held)


def test_stop_halts_streaming_and_the_next_command_restarts_from_the_arm():
    output, sent, clock = make()
    output.command(np.full(7, 0.5), Q0)
    ticks(output, clock, 20)
    output.stop()
    n = len(sent)
    assert ticks(output, clock, 5) == [None] * 5 and len(sent) == n
    q_now = Q0 + 0.05
    output.command(np.zeros(7), q_now)
    np.testing.assert_allclose(ticks(output, clock, 1)[0].position, q_now, atol=1e-9)


def test_setpoint_never_leads_the_measured_arm_by_more_than_max_lead():
    output, sent, clock = make(max_lead=0.1, stale_after=10.0)
    output.command(np.full(7, 1.0), Q0)  # the arm is blocked: measured stays at Q0
    ticks(output, clock, 200)
    # what is sent brakes onto the bound: within a period's rounding (16 urad here)
    assert np.all(np.abs(np.array([s.position for s in sent]) - Q0) <= 0.1 + 1e-4)


def test_thread_streams_at_the_generator_rate_and_closes():
    sent = []
    generator = JointSetpointGenerator(JointLimits(VEL, ACC, 10 * ACC, LOW, HIGH), DT)
    output = RawPositionOutput(generator, sent.append).start()
    try:
        output.command(np.zeros(7), Q0)
        time.sleep(0.25)
        output.command(np.zeros(7), Q0)  # keep it fresh
        time.sleep(0.25)
    finally:
        output.close()
    assert 70 <= len(sent) <= 110  # ~100 at 200 Hz, loose for CI scheduling
    n = len(sent)
    time.sleep(0.05)
    assert len(sent) == n  # closed: no more sends


class FakePublisher:
    def __init__(self, topic):
        self.topic, self.messages = topic, []

    def publish(self, msg):
        self.messages.append(msg)


class FakeNode:
    def __init__(self):
        self.publishers = {}

    def create_publisher(self, msg_type, topic, qos):
        self.publishers[topic] = FakePublisher(topic)
        return self.publishers[topic]


@pytest.fixture
def ros_msgs():
    return pytest.importorskip('baxter_core_msgs.msg'), pytest.importorskip('trajectory_msgs.msg')


def test_sink_sends_raw_position_and_inverse_dynamics_in_limb_order(ros_msgs):
    node = FakeNode()
    limb_order = list(reversed(NAMES))  # the feedforward point must follow the limb's order
    sink = JointCommandPublisher(node, 'right', NAMES, limb_order, inverse_dynamics=True)
    output, _, clock = make()
    output.send = sink
    output.command(np.full(7, 0.5), Q0)
    sp = ticks(output, clock, 3)[-1]
    cmd = node.publishers['/robot/limb/right/joint_command'].messages[-1]
    ff = node.publishers['/robot/limb/right/inverse_dynamics_command'].messages[-1]
    assert cmd.mode == ros_msgs[0].JointCommand.RAW_POSITION_MODE and list(cmd.names) == NAMES
    np.testing.assert_allclose(cmd.command, sp.position)
    np.testing.assert_allclose(ff.positions, sp.position[::-1])
    np.testing.assert_allclose(ff.velocities, sp.velocity[::-1])
    np.testing.assert_allclose(ff.accelerations, sp.acceleration[::-1])


def test_sink_without_inverse_dynamics_sends_only_the_position(ros_msgs):
    node = FakeNode()
    JointCommandPublisher(node, 'right', NAMES, NAMES, inverse_dynamics=False)
    assert list(node.publishers) == ['/robot/limb/right/joint_command']


class Steer:
    """A stand-in for inputs.steer.CuffSteer: a fixed joint offset, and whether it was reset."""

    def __init__(self, added):
        self.added, self.resets = np.asarray(added, float), 0

    def __call__(self, period, q_plan):
        return self.added, np.zeros(7)

    def reset(self):
        self.resets += 1


def test_an_offset_is_sent_but_never_enters_the_setpoint_the_servo_closes_on():
    output, sent, clock = make(stale_after=10.0)
    output.offset = Steer(np.r_[0.05, np.zeros(6)])
    output.command(np.zeros(7), Q0)
    ticks(output, clock, 100)  # the limiter takes the 0.05 rad step in about 0.22 s
    assert np.allclose(sent[-1].position, Q0 + [0.05, 0, 0, 0, 0, 0, 0])  # Baxter gets the offset
    assert np.allclose(output.position, Q0)  # the pose servo does not: it would undo it
    assert np.allclose(output.commanded, sent[-1].position)  # steering checks the arm against this
    output.stop()
    assert output.offset.resets == 1 and output.commanded is None


def test_an_arm_steered_off_by_the_offset_does_not_move_the_setpoint():
    """max_lead compares the setpoint with the arm less the offset: a steered arm is not a blocked one, so
    the plan plays exactly as without steering."""

    def run(added):
        output, sent, clock = make(max_lead=0.1, stale_after=10.0)
        output.offset = Steer(added)
        output.command(np.full(7, 0.5), Q0)
        planned = []
        for _ in range(80):
            ticks(output, clock, 1)
            output.command(np.full(7, 0.5), sent[-1].position)  # the arm follows what is sent
            planned.append(output.position)
        return np.array(planned)

    steered = run(np.r_[0.3, np.zeros(6)])  # steered further than max_lead
    assert np.allclose(steered, run(np.zeros(7)))


def test_a_jumping_offset_never_takes_what_is_sent_past_the_velocity_and_acceleration_limits():
    output, sent, clock = make(stale_after=10.0, max_lead=10.0)
    rng = np.random.default_rng(0)
    steer = Steer(np.zeros(7))
    output.offset = steer
    output.command(np.full(7, 1.0), Q0)  # the plan moves too
    for _ in range(400):
        steer.added = rng.uniform(-0.3, 0.3, 7) if rng.random() < 0.05 else steer.added
        ticks(output, clock, 1)
    q = np.array([setpoint.position for setpoint in sent])
    v = np.diff(q, axis=0) / DT
    assert np.all(np.abs(v) <= VEL + 1e-9)
    assert np.all(np.abs(np.diff(v, axis=0)) / DT <= ACC + 1e-6)


def test_the_limiter_reaches_a_reachable_target_at_once_and_stops_on_a_far_one_without_overshoot():
    limiter = Limiter(VEL, ACC, DT)
    limiter.reset(np.zeros(7))
    assert np.allclose(limiter.step(np.full(7, 1e-5)).position, 1e-5)  # within one period's reach
    limiter.reset(np.zeros(7))
    path = np.array([limiter.step(np.full(7, 0.5)).position for _ in range(600)])
    assert np.all(path <= 0.5 + 1e-3) and np.allclose(path[-1], 0.5, atol=1e-6)


def test_the_feedforward_acceleration_is_the_generators_however_the_offset_ripples():
    output, sent, clock = make(stale_after=10.0, max_lead=10.0)
    rng = np.random.default_rng(1)
    steer = Steer(np.zeros(7))
    output.offset = steer
    output.command(np.full(7, 1.0), Q0)
    for _ in range(200):
        steer.added = rng.normal(0.0, 1e-4, 7)  # sensor-level ripple in the offset
        ticks(output, clock, 1)
    assert np.all(np.abs([setpoint.acceleration for setpoint in sent]) <= ACC + 1e-6)
    assert np.allclose(sent[-1].acceleration, output.generator.state.acceleration)


def test_torque_target_carries_the_setpoint_and_the_torque_its_motion_takes(ros_msgs):
    class Dynamics:
        def inverse_dynamics(self, q, qd, qdd):
            return 2.0 * np.asarray(qdd)

    node = FakeNode()
    output, _, clock = make()
    output.send = TorqueTargetPublisher(node, 'right', Dynamics())
    output.command(np.full(7, 0.5), Q0)
    sp = ticks(output, clock, 5)[-1]
    point = node.publishers['/robot/limb/right/torque_target'].messages[-1]
    np.testing.assert_allclose(point.positions, sp.position)
    np.testing.assert_allclose(point.velocities, sp.velocity)
    np.testing.assert_allclose(point.effort, 2.0 * sp.acceleration)
    assert '/robot/limb/right/joint_command' not in node.publishers  # Baxter never sees it


def test_while_held_sends_to_the_torque_loop_only_while_the_cuff_is_held():
    free, held, cuff = [], [], {'held': False}
    send = WhileHeld(free.append, held.append, lambda: cuff['held'])
    send('a')
    cuff['held'] = True
    send('b')
    cuff['held'] = False
    send('c')
    assert free == ['a', 'c'] and held == ['b']


def test_while_held_holds_the_arm_where_the_hand_let_go_until_unlatched():
    """The setpoint playing at the let-go is the plan's, not the arm's: position mode gets the arm's joints."""
    free, held, state = [], [], {'held': True}
    arm = np.full(7, 0.3)
    send = WhileHeld(free.append, held.append, lambda: state['held'], lambda: arm)
    plan = Setpoint(np.full(7, 0.8), np.ones(7), np.zeros(7))
    send(plan)
    state['held'] = False
    send(plan)
    send(plan)
    assert len(held) == 1 and all(np.array_equal(s.position, arm) and not s.velocity.any() for s in free)
    send.unlatch()
    send(plan)
    assert free[-1] is plan


def test_an_unlatch_before_the_stream_sees_the_let_go_still_frees_the_stream():
    """The teleop's loop can see the let-go and unlatch before the stream's next call does: rollout 6 held the
    arm at the let-go for good that way. The stream already holds at the arm, so no latch is needed."""
    free, state = [], {'held': True}
    send = WhileHeld(free.append, lambda s: None, lambda: state['held'], lambda: np.full(7, 0.3))
    send(Setpoint(np.zeros(7), np.zeros(7), np.zeros(7)))
    state['held'] = False
    send.unlatch()  # before the stream's next call
    plan = Setpoint(np.full(7, 0.8), np.ones(7), np.zeros(7))
    send(plan)
    send(plan)
    assert free[-1] is plan


def test_a_resolved_let_go_does_not_skip_the_next_one():
    free, state = [], {'held': True}
    arm = np.full(7, 0.3)
    send = WhileHeld(free.append, lambda s: None, lambda: state['held'], lambda: arm)
    plan = Setpoint(np.full(7, 0.8), np.ones(7), np.zeros(7))
    send(plan)
    state['held'] = False
    send.unlatch()
    send(plan)
    state['held'] = True
    send(plan)
    state['held'] = False
    send(plan)
    assert np.array_equal(free[-1].position, arm)


def test_while_held_tells_the_torque_loop_to_let_go_at_once():
    released = []
    state = {'held': True}
    send = WhileHeld(lambda s: None, lambda s: None, lambda: state['held'], lambda: np.zeros(7))
    send.held = type('T', (), {'__call__': lambda self, s: None, 'release': lambda self: released.append(1)})()
    send(Setpoint(np.zeros(7), np.zeros(7), np.zeros(7)))
    state['held'] = False
    send(Setpoint(np.zeros(7), np.zeros(7), np.zeros(7)))
    assert released


def test_while_held_never_sends_a_jump_in_position_mode():
    """Whatever it is fed after the hand lets go, each position command moves at most max_speed from the last."""
    free, state, clock = [], {'held': True}, [0.0]
    send = WhileHeld(free.append, lambda s: None, lambda: state['held'], lambda: np.zeros(7), np.ones(7))
    send._clock = lambda: clock[0]
    send(Setpoint(np.full(7, 0.5), np.zeros(7), np.zeros(7)))
    state['held'] = False
    send(Setpoint(np.full(7, 0.5), np.zeros(7), np.zeros(7)))  # the stream sees the let-go: latched
    send.unlatch()
    free.clear()
    for k in range(1, 6):
        clock[0] = 0.01 * k
        send(Setpoint(np.full(7, 0.5), np.zeros(7), np.zeros(7)))  # the plan, far from the arm at 0
    steps = np.diff([np.zeros(7)] + [s.position for s in free], axis=0)
    assert np.all(np.abs(steps) <= 0.01 + 1e-9)


def test_the_stream_holds_from_the_hold_not_its_last_setpoint():
    sent, clock = [], [0.0]
    stream = ReplayStream(sent.append, lambda: clock[0])
    stream.play(Trajectory(np.array([0.0, 1.0]), np.vstack([np.full(7, 0.5), np.full(7, 0.5)])), 0.0)
    stream.tick()
    stream.hold_at(np.zeros(7))
    clock[0] = 0.01
    stream.tick()
    assert np.array_equal(sent[-1].position, np.zeros(7))


def test_raw_output_guard_holds_and_resets_generator_when_blocked():
    class _WallGuard:
        def allows(self, q_from, q_to):
            return q_to[0] <= Q0[0] + 0.02 or (q_from is not None and q_to[0] < q_from[0])

    output, sent, clock = make(stale_after=10.0)
    output.guard = _WallGuard()
    output.command(np.array([0.5, 0, 0, 0, 0, 0, 0]), Q0)
    ticks(output, clock, 50)
    held = sent[-1].position.copy()
    assert held[0] <= Q0[0] + 0.02
    # Generator/limiter reset at wall: velocity/accel zero and backing out works immediately
    assert np.allclose(sent[-1].velocity, 0.0) and np.allclose(output.velocity, 0.0)
    output.command(np.array([-0.5, 0, 0, 0, 0, 0, 0]), held)
    ticks(output, clock, 10)
    assert sent[-1].position[0] < held[0]
