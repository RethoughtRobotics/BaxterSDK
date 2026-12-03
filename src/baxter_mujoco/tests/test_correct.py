"""When the expert takes over a policy attempt (datagen.correct.trigger), on scripted series as test_outcome's."""

import numpy as np
from test_outcome import BOX, CUP, GRASP, HOME, IDENTITY, LAYOUT, RATE, UP, grasp_and_lift

from baxter_mujoco import scenes
from baxter_mujoco.datagen.correct import MISS, TAKEOVER_STALL, moved, trigger
from baxter_mujoco.datagen.cup import CupTask
from baxter_mujoco.datagen.outcome import STALL, Attempt


def first_trigger(keys, timeout=40.0):
    """(reason, time) of the first takeover over keyframes as test_outcome.score's, or (None, end)."""
    attempt = Attempt(CupTask(), LAYOUT)
    tcp, grip, cup, t = HOME.copy(), 100.0, CUP.copy(), 0.0
    for seconds, goal, opening, attached in keys:
        start = tcp
        for k in range(1, int(seconds * RATE) + 1):
            tcp = start + (goal - start) * k / int(seconds * RATE)
            grip = opening
            if attached:
                cup = tcp - GRASP
            elif cup[2] > scenes.TABLE_TOP + 0.006:
                cup = np.array([cup[0], cup[1], scenes.TABLE_TOP])
            attempt.add(t, tcp, grip, cup, IDENTITY, BOX, IDENTITY)
            if reason := trigger(attempt, t, timeout):
                return reason, t
            t += 1 / RATE
    return None, t


def test_a_clean_grasp_and_carry_never_triggers():
    over = BOX + GRASP + UP
    assert first_trigger([*grasp_and_lift(), (2.0, over, 10.0, True)])[0] is None


def test_holding_still_triggers_after_the_takeover_stall():
    reason, t = first_trigger([(1.0, HOME + [0.05, 0, 0], 100.0, False), (4.0, HOME + [0.05, 0, 0], 100.0, False)])
    assert reason == 'stalled'
    # the move's last centimetre (0.2 s at 5 cm/s) already counts as still
    assert 1.0 + TAKEOVER_STALL - 0.25 <= t <= 1.0 + TAKEOVER_STALL + 0.05


def test_closing_on_air_beside_the_cup_triggers_a_missed_grasp():
    beside = CUP + GRASP + [0.03, 0, 0]
    # creeping 1 cm a second, so it never stalls, with the gripper closed on nothing
    reason, t = first_trigger([(2.0, beside, 100.0, False), (5.0, beside + [0.05, 0, 0], 10.0, False)])
    assert reason == 'missed grasp'
    assert abs(t - (2.0 + MISS)) < 0.2


def test_dropping_the_cup_away_from_the_container_triggers():
    at = CUP + GRASP
    keys = [*grasp_and_lift(), (1.0, at + UP + [0, -0.05, 0], 100.0, False), (2.0, at + UP, 100.0, False)]
    assert first_trigger(keys)[0] in ('dropped in transit', 'released outside')


def test_the_policys_time_runs_out():
    # always moving, never closing: only the timeout ends it
    keys = [(3.0, HOME + [0.1, 0, 0], 100.0, False), (3.0, HOME, 100.0, False)] * 3
    assert first_trigger(keys, timeout=10.0)[0] == 'timeout'


def test_an_arm_still_since_engage_gets_the_evaluators_stall_first():
    # the policy's first chunk is slow to come: no takeover at TAKEOVER_STALL, only at STALL
    reason, t = first_trigger([(STALL + 3.0, HOME, 100.0, False)], timeout=STALL + 10.0)
    assert reason == 'stalled'
    assert abs(t - STALL) < 0.1


def test_moved_is_false_until_the_tcp_leaves_its_start():
    attempt = Attempt(CupTask(), LAYOUT)
    for k in range(10):
        attempt.add(k / RATE, HOME + [0.001 * k, 0, 0], 100.0, CUP, IDENTITY, BOX, IDENTITY)
    assert not moved(attempt)
    attempt.add(1.0, HOME + [0.05, 0, 0], 100.0, CUP, IDENTITY, BOX, IDENTITY)
    assert moved(attempt)
