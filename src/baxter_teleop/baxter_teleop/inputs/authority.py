"""Graded authority between the person at the cuff and the plan, set through Baxter's own joint stiffness.

Baxter holds its commanded angles like a spring, torque = K (target - angle), and scales K itself on
/robot/limb/<arm>/command_stiffness (std_msgs/UInt32, %; undocumented, InteractionReflexController in the robot's
100 Hz loop). The target stays the plan, so the plan keeps playing at full speed and only how hard it pulls changes:

    a      = how much of the arm is the person's, 0 to 1
    push   = the larger of |hand torque| on s0 to e1 over full_torque, and on w0 to w2 over WRIST_SHARE full_torque
    target = clip(push, 0, 1) while the cuff is held, else 0
    a      rises toward the target with time constant RISE while held and never falls while held; released, it
           decays to 0 with DECAY
    K      = 100 - (100 - FLOOR) a   %,  raised at most MAX_RAISE %/s, lowered at once

Held, a only rises: the hardest push so far sets it. Were it to follow the push, it would defeat itself: an arm that
gives way needs less push, so a would fall, K would rise and the plan would pull the arm home (2026-12-15 16:09 test).

full_torque is the one setting: the push, in N m on the arm, that takes all the authority. The rest are fixed by
measurement (follow_probe stiffness tests, 2026-12-15):
- FLOOR: below about 15 % the arm's own loop pumps energy into large swings and oscillates.
- MAX_RAISE: a step up in K with the arm far from its target releases the spring's stored energy at once (a 0 to 100
  step lurched at 9.5 rad/s); lowering K only lets the spring give back energy the person put in.
- RISE: taking over must be quicker than a person's reaction (0.15 to 0.2 s), so a deliberate push is never fought.
- DECAY: the handback, the teleop's own (teleop.yaml steer.decay, the age of the policy's merged chunks).
- MAX_SPEED: a joint faster than this is not being guided (guided pushes stayed under 1.6 rad/s); the authority
  drops to 0 at once and K climbs back at MAX_RAISE. Nothing else may soften the arm while this runs: the follow
  loop on top of a low K ran away (2026-12-15, e-stopped).
"""

import numpy as np

from ..settings import STEER

FULL = 100  # %, Baxter's stiffness at rest
ARM, WRIST = slice(0, 4), slice(4, 7)
WRIST_SHARE = 0.25  # the wrist's full push as a share of the arm's: its joints are lighter and nearer the hand
FLOOR = 20.0  # %
MAX_RAISE = 100.0  # %/s
RISE = 0.1  # s
DECAY = float(STEER['decay'])  # s
MAX_SPEED = 2.0  # rad/s, any joint


class Authority:
    """a and the stiffness to command, one period at a time, without ROS."""

    def __init__(self, full_torque=4.0):
        self.full_torque = float(full_torque)
        self.a, self.stiffness, self.tripped = 0.0, float(FULL), False

    def step(self, dt, hand_torque, held, speed=0.0):
        """(a, stiffness in %) one period on. `hand_torque` (7,) is the push in N m from the cuff's tare, `speed`
        the fastest joint's speed in rad/s."""
        torque = np.asarray(hand_torque, float)
        push = max(
            np.linalg.norm(torque[ARM]) / self.full_torque,
            np.linalg.norm(torque[WRIST]) / (WRIST_SHARE * self.full_torque),
        )
        self.tripped = speed > MAX_SPEED
        if self.tripped:
            self.a = 0.0
        elif held:
            target = min(push, 1.0)
            if target > self.a:
                self.a += (target - self.a) * dt / (dt + RISE)
        else:
            self.a -= self.a * dt / (dt + DECAY)
        wanted = FULL - (FULL - FLOOR) * self.a
        self.stiffness = min(wanted, self.stiffness + MAX_RAISE * dt)
        return self.a, self.stiffness
