"""Graded authority between the person at the cuff and the plan, set through Baxter's own joint stiffness.

Baxter holds its commanded angles like a spring, torque = K (target - angle), and scales K itself on
/robot/limb/<arm>/command_stiffness (std_msgs/UInt32, %; undocumented, InteractionReflexController in the robot's
100 Hz loop). The target stays the plan, so the plan keeps playing at full speed and only how hard it pulls changes:

    a      = how much of the arm is the person's, 0 to 1
    target = clip(|hand torque| / full_torque, 0, 1) while the cuff is held, else 0
    a      rises toward the target with time constant `rise` and falls with `decay` (fast to take, slow to give back)
    K      = 100 - (100 - floor) a   %,  raised at most `max_raise` %/s, lowered at once

Two measured limits shape it (follow_probe stiffness tests, 2026-12-15). Below about 15 % the arm's own loop pumps
energy into large swings and oscillates, so K never goes below `floor`. A step up in K with the arm far from its target
releases the spring's stored energy at once (a 0 to 100 step lurched at 9.5 rad/s), so K only rises at `max_raise`:
lowering K only lets the spring give back energy the person put in, raising it is what can add energy.
"""

import numpy as np

FULL = 100  # %, Baxter's stiffness at rest
ARM = slice(0, 4)  # s0 to e1: the person's push shows here; the wrist's torques are small and noisy


class Authority:
    """a and the stiffness to command, one period at a time, without ROS."""

    def __init__(self, full_torque=8.0, rise=0.1, decay=0.7, floor=20.0, max_raise=100.0):
        self.full_torque, self.rise, self.decay = float(full_torque), float(rise), float(decay)
        self.floor, self.max_raise = float(floor), float(max_raise)
        self.a, self.stiffness = 0.0, float(FULL)

    def step(self, dt, hand_torque, held):
        """(a, stiffness in %) one period on. `hand_torque` (7,) is the push in N m, from the cuff's tare."""
        push = float(np.linalg.norm(np.asarray(hand_torque, float)[ARM])) if held else 0.0
        target = min(push / self.full_torque, 1.0)
        lag = self.rise if target > self.a else self.decay
        self.a += (target - self.a) * dt / (dt + lag)
        wanted = FULL - (FULL - self.floor) * self.a
        self.stiffness = min(wanted, self.stiffness + self.max_raise * dt)
        return self.a, self.stiffness
