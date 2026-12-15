"""One slider between the plan and the person at the cuff: 0 the arm is stiff on the plan, 1 it is zero-g.

Baxter holds its commanded angles like a spring, torque = K (target - angle), and scales K itself on
/robot/limb/<arm>/command_stiffness (std_msgs/UInt32, %; undocumented, InteractionReflexController in the robot's
100 Hz loop). The target stays the plan, so the plan keeps playing at full speed and only how hard it pulls changes.
While the cuff is held:

    share < 1:   K = 100 - (100 - FLOOR) share   %
    share = 1:   Baxter's own cuff zero-g (its gravity compensation, no spring), with K left at FLOOR

Released: catch, then glide (Glide below). The target is moved to where the arm is, and K climbs
back to 100 at CATCH_RAISE, fast: with no gap between target and arm the spring holds no energy to release, so a fast
climb only stops the arm where it was let go, before the hand's vanished force (gravity-model error, the soft spring's
pull) can swing it (the 16:20 release jerk). The target then glides back to the plan over `return_time`. In zero-g
nothing is sent (ReplayStream.paused): Baxter acts on commands even in its cuff zero-g, so a command left on the plan
snaps the arm there on release (16:23, the wrist at 3.5 rad/s), and one built from the measured joints is positive
feedback (16:39, a runaway to the wrist's limit). The release is the cuff's raw switch, as Baxter's own: on it the
stream resumes from the arm's pose and the glide starts there. The measured pose seeds the target once, at release,
and is never fed back. The spring is never what brings the arm home:
on a low K it swung back and overshot, more the slower K rose (2026-12-15 16:16), and a fast rise from far away
snapped (0.8 s felt rushed). Both limits are measured (follow_probe
stiffness tests, 2026-12-15):
- FLOOR: below about 15 % the arm's own position loop pumps energy into large swings and oscillates, so the last step
  to zero-g is Baxter's zero-g mode, which has no position loop, not a lower K.
- MAX_RAISE: a step up in K with the arm far from its target releases the spring's stored energy at once (a 0 to 100
  step lurched at 9.5 rad/s); lowering K only lets the spring give back energy the person put in.
- MAX_SPEED: in the stiffness band a joint faster than this is not being guided (guided pushes stayed under
  1.6 rad/s): K climbs back. Not in Baxter's zero-g, where a person moves the wrist at 2 to 5 rad/s and the guard
  fought them (2026-12-15 16:12 test). Nothing else may soften the arm meanwhile: the follow loop on top of a low K ran away.
"""

import numpy as np

FULL = 100  # %, Baxter's stiffness at rest
FLOOR = 20.0  # %
MAX_RAISE = 100.0  # %/s, whenever the target may be far from the arm (the speed guard)
CATCH_RAISE = 800.0  # %/s, on release, the target at the arm: FLOOR to FULL in 0.1 s
MAX_SPEED = 2.0  # rad/s, any joint


class Authority:
    """The stiffness to command and whether to let Baxter's zero-g in, one period at a time, without ROS."""

    def __init__(self, share=0.0, return_time=1.5):
        self.share = float(share)  # the slider, 0 to 1
        self.return_time = float(return_time)  # s, the target's glide back to the plan after release
        self.stiffness, self.zero_g, self.tripped = float(FULL), False, False

    def step(self, dt, held, speed=0.0):
        """(stiffness in %, zero_g) one period on; `speed` is the fastest joint's in rad/s."""
        native = held and self.share >= 1.0  # Baxter's own zero-g: stable, and a guided arm moves fast in it
        self.tripped = speed > MAX_SPEED and not native
        engaged = held and not self.tripped
        self.zero_g = engaged and self.share >= 1.0
        wanted = FULL - (FULL - FLOOR) * min(max(self.share, 0.0), 1.0) if engaged else FULL
        raise_rate = CATCH_RAISE if not held else MAX_RAISE
        self.stiffness = min(wanted, self.stiffness + raise_rate * dt)
        return self.stiffness, self.zero_g


GLIDE_MAX = 1.5  # rad, per joint: the farthest from the plan a target starts its glide
GLIDE_RATE = 1.0  # rad/s, per joint: the fastest the target glides home


class Glide:
    """The target's offset from the plan, added to every setpoint: seeded at release, then gliding home."""

    def __init__(self):
        self.offset = np.zeros(7)

    def seed(self, q, q_plan):
        """Start the glide from the pose q: the target is where the arm is."""
        self.offset = np.clip(np.asarray(q, float) - q_plan, -GLIDE_MAX, GLIDE_MAX)

    def step(self, dt, return_time):
        """The offset one period on: it decays to 0 with time constant `return_time`, at most GLIDE_RATE."""
        change = -self.offset * dt / (dt + return_time)
        self.offset = self.offset + np.clip(change, -GLIDE_RATE * dt, GLIDE_RATE * dt)
        return self.offset
