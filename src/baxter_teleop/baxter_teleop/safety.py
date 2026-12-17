"""Validation policy for cartesian delta command streams."""

import numpy as np


class CommandValidator:
    """Stateful guard that validates modality deltas before IK is applied."""

    def __init__(
        self,
        dt,
        max_linear_velocity,
        max_angular_velocity,
        max_linear_delta,
        max_angular_delta,
        max_delta_jump,
    ):
        self.dt = float(dt)
        self.max_linear_velocity = float(max_linear_velocity)
        self.max_angular_velocity = float(max_angular_velocity)
        self.max_linear_delta = float(max_linear_delta)
        self.max_angular_delta = float(max_angular_delta)
        self.max_delta_jump = float(max_delta_jump)
        self._last_accepted_delta = np.zeros(6, dtype=np.float32)

    def validate(self, delta, logger=None):
        """Return True when delta is safe to apply, otherwise False."""
        linear_norm = float(np.linalg.norm(delta[:3]))
        angular_norm = float(np.linalg.norm(delta[3:]))

        if linear_norm > self.max_linear_delta:
            self._warn(
                logger,
                f'Rejected delta: linear magnitude {linear_norm:.6f} exceeds {self.max_linear_delta:.6f}',
            )
            return False

        if angular_norm > self.max_angular_delta:
            self._warn(
                logger,
                f'Rejected delta: angular magnitude {angular_norm:.6f} exceeds {self.max_angular_delta:.6f}',
            )
            return False

        linear_velocity = linear_norm / self.dt
        angular_velocity = angular_norm / self.dt

        if linear_velocity > self.max_linear_velocity:
            self._warn(
                logger,
                f'Rejected delta: linear velocity {linear_velocity:.6f} exceeds {self.max_linear_velocity:.6f}',
            )
            return False

        if angular_velocity > self.max_angular_velocity:
            self._warn(
                logger,
                f'Rejected delta: angular velocity {angular_velocity:.6f} exceeds {self.max_angular_velocity:.6f}',
            )
            return False

        jump = float(np.linalg.norm(delta - self._last_accepted_delta))
        if jump > self.max_delta_jump:
            self._warn(logger, f'Rejected delta: jump {jump:.6f} exceeds {self.max_delta_jump:.6f}')
            return False

        return True

    def mark_accepted(self, delta):
        """Update internal continuity state after a command is accepted."""
        self._last_accepted_delta = np.asarray(delta, dtype=np.float32)

    @staticmethod
    def _warn(logger, msg):
        if logger is not None:
            logger.warn(msg)


class HeadKeepOut:
    """A sphere around Baxter's head and screen that the arm's elbow, wrist and TCP must not enter.

    Baxter's own collision avoidance acts only in its position mode; raw position and torque commands bypass it,
    so a played plan needs its own. Head (0.06, 0, 0.686) and screen (0.183, 0, 0.686) are the URDF's frames in
    the base frame (baxter_description); the centre lies between them and the radius covers the screen's
    corners with a link's thickness to spare. allows() lets a step leave or skirt the sphere, never go deeper.
    """

    CENTER = (0.12, 0.0, 0.69)  # m, base frame
    RADIUS = 0.25  # m

    def __init__(self, kinematics, center=CENTER, radius=RADIUS):
        self.kinematics, self.center, self.radius = kinematics, np.asarray(center, dtype=float), float(radius)

    def clearance(self, q):
        """The least distance (m) of the elbow, wrist or TCP outside the sphere at joints q; negative inside."""
        return float(np.min(np.linalg.norm(self.kinematics.points(q) - self.center, axis=1))) - self.radius

    def allows(self, q_from, q_to):
        """Whether a step from q_from to q_to may be commanded: it ends outside, or goes no deeper in."""
        after = self.clearance(q_to)
        return after >= 0.0 or q_from is None or after >= self.clearance(q_from)


class Stall:
    """The arm is not following its setpoints: Baxter's collision detection has stopped it (a contact force it
    takes for a collision halts the arm for about 2 s, then lets it go), or anything else holds it back.

    A stream that plays on meanwhile stores the plan's motion as a gap between setpoint and arm, which the arm
    closes at once when freed: on a plug-in rollout a 2 s collision stop left the elbow 1.1 rad behind and freed
    it at 2 rad/s. The caller holds the setpoint at the measured arm while `stuck`, so no gap is ever stored.

    LIMIT: on recorded rollouts the arm trails a free setpoint by at most 0.053 rad, so twice that is a stall.
    """

    LIMIT = 0.1  # rad, largest joint error

    def __init__(self, limit=LIMIT):
        self.limit = float(limit)
        self.collision = False  # set from /robot/limb/<arm>/collision_detection_state

    def stuck(self, commanded, measured):
        if self.collision:
            return True
        if commanded is None:
            return False
        return bool(np.max(np.abs(np.asarray(commanded) - np.asarray(measured))) > self.limit)
