"""Plan input: a policy's timed TCP plan as a joint trajectory, played as replay plays a demo.

The policy runtime (RethoughtAI) publishes, every policy step, its plan from now on: a nav_msgs/Path of
TCP poses in the base frame, each stamped with the time it is due. Each new plan's poses are turned
into joints by tcp_ik (from the joints being played, or the measured arm when none are: the least joint
motion), and the teleop's replay stream plays them. The teleop's servo, velocity IK and setpoint
smoothing are not used.

What is played is one curve through the joint knots already played (the last HISTORY s) and the new
plan's: a cubic smoothing spline per joint (penalty LAM on the second derivative), position, velocity
and acceleration from the same curve. The plan's future is known, so the smoothing is zero-phase and
adds no lag, and the knots already played keep the curve close to what is playing where a new plan
takes over. A plan played from its own start instead (replay.Trajectory per plan) kinks at each replanning step:
this spline approach produces substantially lower commanded acceleration than raw chunk stepping.

The smoothing spline passes near its knots, not through them, so a new curve need not start where the
old one is now. When a new plan's joints differ from the old (consecutive chunks disagreeing slightly),
that gap would step the setpoint in one 5 ms tick. Each new curve is therefore continued from the setpoint playing now: the difference
in position, velocity and acceleration decays to zero over BLEND s along a quintic, the polynomial
of least degree matching all three at both ends (Craig, Introduction to Robotics, 3rd ed., 7.3), so
the inverse dynamics feedforward sees a continuous acceleration too.

BLEND is the shortest span, not a fixed one. A quintic closing a gap e from rest peaks at 1.875 e / T,
so a fixed span asks for a speed proportional to the gap: after a cuff release the arm can be 5 cm and
0.9 rad of wrist from the plan, and 0.2 s asked for more than the speed gate passes (it held w1 at its
2.0 rad/s for 0.1 s, a jolt). The span is therefore the shortest, from BLEND up in steps of SPAN_STEP,
whose blended command (the plan's velocity plus the offset's) stays within the speed gate's limits
(baxter_interface.speed_gate.JC_VELOCITY), and whose offset accelerates within the teleop's joint
acceleration limits (settings LIMITS.acceleration, above which steps ring Baxter's wrist), on every
joint, up to MAX_SPAN. The plan keeps its own timing and motion: only the catch-up onto it is longer,
and only by as much as the gap needs.

Near a joint limit the IK can stop reaching its plan while still returning joints: with the elbow on its
limit at the singular straight arm and the wrist bending to compensate, the clipped solution moves the
TCP away from the plan and the joints jump between plans. Only a plan's followable knots are played,
those before the first with a position error above MAX_IK_ERROR, so the arm slows at the edge of what it
can reach and goes on when a new plan comes back inside. With fewer than MIN_KNOTS followable it holds,
until a plan can be followed. Joint speed is bounded by the replay stream, setpoint by setpoint.
"""

import threading

import numpy as np
from nav_msgs.msg import Path
from scipy.interpolate import make_smoothing_spline
from scipy.spatial.transform import Rotation

from baxter_interface.speed_gate import JC_VELOCITY

from ..replay import Trajectory
from ..settings import LIMITS
from ..tcp_ik import joints_along

MIN_SPAN = 0.1  # s: a plan must cover this much to be played
HISTORY = 0.4  # s of knots already played kept in the curve
LAM = 1e-4  # smoothing spline penalty: within ~0.65 deg of the plan's joints on a recorded demo
BLEND = 0.2  # s, the shortest span for a new curve to reach its plan from the setpoint playing
SPAN_STEP = 1.25  # each longer span tried is this much longer: within 25 % of the shortest within the limits
MAX_SPAN = 2.0  # s: a gap the limits cannot close sooner is closed over this, the speed gate clipping the rest
SPEED_LIMIT = np.array(list(JC_VELOCITY.values()))  # rad/s, s0 .. w2: the speed gate's
MAX_IK_ERROR = 0.06  # m: reachable plans solve to well under a millimetre, a clipped one to tens of mm or more
MIN_KNOTS = 5  # followable knots needed to move at all, the fewest the smoothing spline can fit
REPORT_KNOTS = 8  # a plan cut below this is logged: the next plan replaces any further knots before they play


def followable(errors):
    """How many leading knots of a plan, with IK position errors (N,) in m, can be played."""
    bad = errors > MAX_IK_ERROR
    return int(np.argmax(bad)) if bad.any() else len(errors)


class SmoothJoints:
    """(q, qd, qdd) at t from one cubic smoothing spline per joint through knots (t (N,), q (N, 7)), as
    replay.Trajectory's interface; held at its ends outside them."""

    def __init__(self, t, q, lam=LAM):
        self.splines = [make_smoothing_spline(t, q[:, j], lam=lam) for j in range(q.shape[1])]
        self.velocity = [s.derivative(1) for s in self.splines]
        self.acceleration = [s.derivative(2) for s in self.splines]
        self.duration = float(t[-1])

    def __call__(self, t):
        t = float(np.clip(t, 0.0, self.duration))
        return (
            np.array([s(t) for s in self.splines]),
            np.array([v(t) for v in self.velocity]),
            np.array([a(t) for a in self.acceleration]),
        )


def quintic(e, v, a, T):
    """(6, n) coefficients c_k of sum c_k s^k: (e, v, a) at s = 0 and all zero at s = T."""
    ends = np.array([[T**3, T**4, T**5], [3 * T**2, 4 * T**3, 5 * T**4], [6 * T, 12 * T**2, 20 * T**3]])
    start = np.array([e + v * T + a * T**2 / 2, v + a * T, a])  # what the first three terms reach at T
    return np.vstack([e, v, a / 2, np.linalg.solve(ends, -start)])


def blend_span(curve, t, e, v, a, limit=SPEED_LIMIT, acceleration=None, samples=40):
    """The shortest span from BLEND (steps of SPAN_STEP, at most MAX_SPAN) over which closing the offset
    (e, v, a) keeps `curve`'s velocity plus the offset's within `limit`, and the offset's acceleration within
    `acceleration` (default LIMITS.acceleration), on every joint (as many as `e` has, in order)."""
    limit = np.asarray(limit, dtype=float)[: len(e)]
    acceleration = np.asarray(LIMITS.acceleration if acceleration is None else acceleration, dtype=float)[: len(e)]
    k = np.arange(6)
    plan = np.array([curve(t + si)[1] for si in np.linspace(0.0, MAX_SPAN, samples * 4)])
    # Never tighter than what plays at the switch: an offset can only start from it.
    limit = np.maximum(limit, np.abs(plan[0] + v))
    acceleration = np.maximum(acceleration, np.abs(a))
    T = BLEND
    while True:
        s = np.linspace(0.0, T, samples)
        c = quintic(e, v, a, T)
        speed = (k[1:] * s[:, None] ** (k[1:] - 1)) @ c[1:]  # (samples, n): the offset's
        accel = (k[2:] * (k[2:] - 1) * s[:, None] ** (k[2:] - 2)) @ c[2:]
        own = plan[np.searchsorted(np.linspace(0.0, MAX_SPAN, samples * 4), s).clip(0, len(plan) - 1)]
        if (np.all(np.abs(own + speed) <= limit) and np.all(np.abs(accel) <= acceleration)) or T >= MAX_SPAN:
            return min(T, MAX_SPAN)
        T *= SPAN_STEP


class Continued:
    """`curve` (replay.Trajectory's interface) from local time `t` on, offset so that at `t` it plays
    (q, qd, qdd): the offset decays to zero along a quintic over `span` s, by default the shortest within
    the speed gate's limits (blend_span)."""

    def __init__(self, curve, t, q, qd, qdd, span=None):
        self.curve, self.t, self.duration = curve, float(t), curve.duration
        e = np.subtract(q, curve(t)[0])
        v = np.subtract(qd, curve(t)[1])
        a = np.subtract(qdd, curve(t)[2])
        self.span = float(blend_span(curve, self.t, e, v, a) if span is None else span)
        self.coefficients = quintic(e, v, a, self.span)  # (6, 7), c_k s^k

    def __call__(self, t):
        q, qd, qdd = self.curve(t)
        s = max(0.0, float(t) - self.t)  # nothing plays it before the switch but clock rounding
        if s < self.span:
            c, k = self.coefficients, np.arange(6)
            q = q + (s**k) @ c
            qd = qd + (k[1:] * s ** (k[1:] - 1)) @ c[1:]
            qdd = qdd + (k[2:] * (k[2:] - 1) * s ** (k[2:] - 2)) @ c[2:]
        return q, qd, qdd


class PlanTarget:
    """The newest plan as (trajectory, t0) for the replay stream, or None to hold."""

    def __init__(self, node, topic, kinematics, stale_after=0.2, async_solve=False):
        self.node, self.kinematics, self.stale_after = node, kinematics, float(stale_after)
        self.async_solve = bool(async_solve)
        self.goal = None  # (position, Rotation) due now, for telemetry
        self._moving = False  # read by the teleop's cuff handling
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._path = None  # (t (N,), positions (N, 3), Rotations): the newest plan received
        self._played = None  # (path it was built from, (trajectory, t0))
        self._history = []  # (t, q): the knot due at each plan's start, as played
        self._gen = 0
        self._q_measured = None
        self._q_playing = None
        self._submitted = None
        self.limited = False  # the newest plan could not be followed to its end
        self._running = self.async_solve
        self._worker = None
        if self.async_solve:
            self._worker = threading.Thread(target=self._solve_loop, name='plan_ik_worker', daemon=True)
            self._worker.start()
        node.create_subscription(Path, topic, self._on_path, 10)

    def _on_path(self, msg):
        t = np.array([p.header.stamp.sec + 1e-9 * p.header.stamp.nanosec for p in msg.poses])
        if len(t) < 2 or np.any(np.diff(t) <= 0) or t[-1] - t[0] < MIN_SPAN:
            return
        positions = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
        o = [p.pose.orientation for p in msg.poses]
        path = (t, positions, Rotation.from_quat([[q.x, q.y, q.z, q.w] for q in o]))
        with self._lock:
            self._path = path
        if self.async_solve:
            self._wake.set()

    def _build_played(self, path, q_measured, q_playing, gen):
        t, positions, rotations = path
        seed = q_measured if q_playing is None else q_playing
        q, errors = joints_along(self.kinematics, seed, positions, rotations, LIMITS.position_low, LIMITS.position_high)
        usable = followable(errors)
        limited = usable < min(REPORT_KNOTS, len(t))
        if limited != self.limited:
            self.limited = limited
            self.node.get_logger().warn(
                f'Plan limited to {usable} of {len(t)} knots' if limited else 'Plan followable again'
            )
        if usable < MIN_KNOTS:
            with self._lock:
                if gen == self._gen:
                    self._path, self._played, self._history = None, None, []
            return None
        t, q = t[:usable], q[:usable]
        with self._lock:
            if gen != self._gen:
                return None
            past = [(tk, qk) for tk, qk in self._history if t[0] - HISTORY <= tk < t[0] - 1e-6]
        knots_t = np.r_[[tk for tk, _ in past], t]
        knots_q = np.vstack([qk for _, qk in past] + [q])
        if len(knots_t) >= 5:
            curve = (SmoothJoints(knots_t - knots_t[0], knots_q), knots_t[0])
        else:  # too few knots for the smoothing spline
            curve = (Trajectory(t - t[0], q), t[0])

        with self._lock:
            if gen != self._gen:
                return None
            blend_now = self.node.get_clock().now().nanoseconds * 1e-9
            cur_playing = self._q_playing if self.async_solve else q_playing
            cur_measured = self._q_measured if (self.async_solve and self._q_measured is not None) else q_measured
            if cur_playing is not None and self._played is not None:  # continue from the setpoint playing now
                old, old_t0 = self._played[1]
                played = (Continued(curve[0], blend_now - curve[1], *old(blend_now - old_t0)), curve[1])
            else:  # nothing playing (first plan, or after a hold or cuff release): leave the arm from rest
                rest = np.zeros_like(cur_measured, dtype=float)
                start = cur_measured if cur_playing is None else cur_playing
                played = (Continued(curve[0], blend_now - curve[1], start, rest, rest), curve[1])
            self._played = (path, played)
            self._history = [*past, (t[0], q[0])]
            return played

    def _solve_loop(self):
        while self._running:
            self._wake.wait(timeout=0.1)
            self._wake.clear()
            while self._running:
                with self._lock:
                    path = self._path
                    if path is None or path is self._submitted or self._q_measured is None:
                        break
                    self._submitted = path
                    q_meas = self._q_measured.copy()
                    q_play = None if self._q_playing is None else self._q_playing.copy()
                    gen = self._gen
                self._build_played(path, q_meas, q_play, gen)

    def plan(self, q_measured, q_playing):
        """(trajectory, t0) of the newest plan, or None to hold (no plan, or none fresh)."""
        self.goal, self._moving = None, False
        now = self.node.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            path = self._path
            self._q_measured = np.asarray(q_measured, dtype=float)
            self._q_playing = None if q_playing is None else np.asarray(q_playing, dtype=float)
            gen = self._gen
            played = self._played
        if path is None or now > path[0][-1] + self.stale_after:
            return None
        if self.async_solve:
            if path is not self._submitted:
                self._wake.set()
            if played is None:
                return None
            result = played[1]
        else:
            if played is None or played[0] is not path:
                result = self._build_played(path, q_measured, q_playing, gen)
                if result is None:
                    return None
            else:
                result = played[1]
        t, positions, rotations = path
        k = int(np.clip(np.searchsorted(t, now), 0, len(t) - 1))
        self.goal, self._moving = (positions[k], rotations[k]), True
        return result

    def reset(self):
        """Drop the plan (a cuff squeeze, home): the next one is built from where the arm is."""
        with self._lock:
            self._gen += 1
            self._path, self._played, self._history, self._submitted = None, None, [], None
        self.limited = False

    def close(self):
        self._running = False
        self._wake.set()
        if self._worker is not None:
            self._worker.join(timeout=1.0)
            self._worker = None
