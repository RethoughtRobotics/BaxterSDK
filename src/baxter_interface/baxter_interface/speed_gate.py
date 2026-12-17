"""The one joint speed limit every command to a Baxter arm passes, whatever sends it.

Baxter's own position mode moves each joint at most JC_VELOCITY (the robot's
MotorControlPlugins/<Arm>VelocityController7DOF/joint_control/JCVelocity, read off the robot). Raw
position mode goes around that controller, so a raw command can ask for any speed, and a fast one sets
off Baxter's contact stop (a 2 s freeze, contact_wait_duration on the robot). The gate holds raw and
plain position commands to the same speed Baxter's own position mode uses:

    each command moves each joint at most JC_VELOCITY * dt from the last command sent to that arm,
    dt the time since it was sent; after STALE s without a command, at most JC_VELOCITY * FIRST from the
    measured joints.

Velocity commands are clipped to JC_VELOCITY. Torque commands pass: the torque loop bounds its own pull.

One gate per arm per process (`SpeedGate.of`), shared by every sender in it (Limb, the raw position
publisher), so a hold sent through one and a stream sent through the other still move at the limit.
"""

import threading
import time

import numpy as np

JC_VELOCITY = {'s0': 1.8, 's1': 1.8, 'e0': 1.8, 'e1': 1.8, 'w0': 2.0, 'w1': 2.0, 'w2': 3.6}  # rad/s
STALE = 0.1  # s without a command: the next starts from the measured joints
FIRST = 0.01  # s of motion the first command after a pause may ask for (one 100 Hz period)


class SpeedGate:
    _gates = {}
    _gates_lock = threading.Lock()

    @classmethod
    def of(cls, arm):
        """The gate of `arm` ('left' or 'right') in this process."""
        with cls._gates_lock:
            if arm not in cls._gates:
                cls._gates[arm] = cls()
            return cls._gates[arm]

    def __init__(self, clock=time.monotonic, limit=JC_VELOCITY, stale=STALE):
        self.clock, self.limit, self.stale = clock, dict(limit), float(stale)
        self.measured = None  # () -> {joint name: angle}, set by Limb
        self._last, self._at = {}, None
        self._lock = threading.Lock()

    def _limits(self, names):
        return np.array([self.limit[name.rsplit('_', 1)[-1]] for name in names])

    def positions(self, names, values):
        """`values` moved toward from the last command by at most the limit: (gated values, whether clipped)."""
        values = np.asarray(values, dtype=float)
        with self._lock:
            now = self.clock()
            fresh = self._at is not None and now - self._at < self.stale
            if fresh:
                start, dt = np.array([self._last.get(n, v) for n, v in zip(names, values)]), now - self._at
            else:
                angles = self.measured() if self.measured is not None else {}
                start, dt = np.array([angles.get(n, v) for n, v in zip(names, values)]), FIRST
            step = self._limits(names) * dt
            gated = start + np.clip(values - start, -step, step)
            self._last.update(zip(names, gated.tolist()))
            self._at = now
        return gated, not np.array_equal(gated, values)

    def velocities(self, names, values):
        """`values` clipped to the limit; a velocity command also restarts position commands from the arm."""
        limits = self._limits(names)
        with self._lock:
            self._at = None
        return np.clip(np.asarray(values, dtype=float), -limits, limits)
