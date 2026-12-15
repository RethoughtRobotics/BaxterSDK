"""Share a playing policy with the person at the cuff through one slider, the node's `stiffness` parameter:
0 the held arm stays stiff on the policy's plan, 1 the squeeze gives Baxter's zero-g.

Baxter holds each commanded angle like a spring, torque = K (setpoint - angle), and scales K on
/robot/limb/<arm>/command_stiffness (std_msgs/UInt32, %; undocumented, read by InteractionReflexController in the
robot's 100 Hz loop). While the cuff is held the policy plans on at full speed, and the slider s sets how much of
its motion reaches the arm, plus the hand's residual:

    stiffness < 1   K = 100 - (100 - FLOOR) s  %, Baxter's cuff zero-g suppressed, and
                    setpoint = grab + (1 - s) (plan - grab) + offset
                    grab: the plan when the hand took the arm;  offset' = dz(tau_hand) / D,
                    D = steer's damping / MAX_SOFTNESS * K / 100
    stiffness = 1   Baxter's own zero-g: `live` is False, so the teleop treats the squeeze as any other, holds
                    the arm, streams nothing, and re-anchors the policy where the hand leaves the arm

Let go below 1, the setpoint starts where the arm is and glides back to the plan over `return_time` (Glide),
while K climbs back to 100 at MAX_RAISE. Measured on the left arm (FinalProject/data/probes/20261215_*):
- FLOOR: below about 15 % Baxter's position loop pumps energy into swings of up to 1.2 rad (a fitted damping of
  -4 to -11 N m s/rad against the joints' friction); at 20 the arm is calm.
- MAX_RAISE: stiffening releases the spring's energy at once: a 0 to 100 step 1 rad from the setpoint lurched at
  9.5 rad/s, and with the setpoint seeded at the arm (6 to 50 mrad off, the measurement being a few ms old) a
  climb in 0.1 s still kicked 10 to 22 N m.
- The residual: K alone cannot make the arm light. Its floor is 20 %, and a plan that moves far (the crate) stretches
  even that spring hard (2 to 8 N m at 20 %). The offset is inputs.steer's admittance, driven by the hand's torque:
  the setpoint moves where the hand pushes, so the spring stops stretching. The hand's torque is the spring's,
  K (q - setpoint), so offset' = K (q - plan - offset) / D: a first-order lag onto the arm with time constant D / K.
  D scales with K, so that time constant is the same at every slider value, the one of steer's softness 2 at full
  K (its stability limit: phase margin 46 degrees at a 2000 N/m grip). Nothing measures the arm's position: a
  setpoint built from it leads a moving arm once its lag is taken out, and that is negative damping (a held arm ran
  away exponentially, crate run 2026-12-15 17:33). No leak while held: on an absolute plan a leak is a spring back to
  the plan, the pull this removes.
- The share of the policy's motion: with the setpoint on the full plan, the plan outran the residual (rate-capped
  for stability) and stretched even the 20 % spring 100 to 250 mrad, 4 to 12 N m in the hand (crate run 17:45). At
  s the arm sees 1 - s of the plan's motion since the grab, so the pull is about K (1 - s) times that motion. The
  policy itself is not slowed: it plans and is recorded as ever. Changes of s while held move at SHARE_RATE.
- The glide: a setpoint left on the plan swings the softened arm back and past it. The measured pose seeds it once.
While held, Baxter's contact safety and collision avoidance are suppressed too: a soft arm pushed by hand reads as a
collision, and avoidance pushes the arm off where the hand takes it (the two arms work close in the crate task).
"""

import numpy as np
from baxter_core_msgs.msg import SEAJointState
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from scipy.spatial.transform import Rotation
from std_msgs.msg import Empty, UInt32

from ..settings import STEER, joint_names
from .steer import MAX_SOFTNESS, Admittance

FULL = 100.0  # %, Baxter's stiffness at rest
FLOOR = 20.0  # %
MAX_RAISE = 115.0  # %/s: FLOOR to FULL in 0.7 s
GLIDE_RATE = 1.0  # rad/s per joint: the fastest the setpoint glides home
PERIOD = 0.02  # s, of the stiffness and suppress messages (Baxter's suppress topics need more than 5 Hz)
RETURN_TIME = 1.5  # s, the slider's start
SHARE_RATE = 1.0  # 1/s: the fastest the held arm's share of the policy's motion changes (no step from the slider)


def stiffness_percent(share):
    """Baxter's K for the slider while the cuff is held, below the slider's top."""
    return FULL - (FULL - FLOOR) * min(max(share, 0.0), 1.0)


class Glide:
    """The setpoint's offset from the plan after a release: seeded at the arm, decaying to 0."""

    def __init__(self):
        self.offset = np.zeros(7)

    def seed(self, q, q_plan):
        self.offset = np.asarray(q, float) - q_plan

    def step(self, dt, return_time):
        change = -self.offset * dt / (dt + return_time)
        self.offset = self.offset + np.clip(change, -GLIDE_RATE * dt, GLIDE_RATE * dt)
        return self.offset


class CuffStiffness:
    """The stream's offset hook (outputs/raw_position.py, replay_stream.py) and the teleop's steer, as
    inputs.steer.CuffSteer is: called each stream period with (period, plan's q), gives (offset, rate)."""

    def __init__(self, node, arm, cuff, stream):
        self.node, self.cuff, self.stream = node, cuff, stream
        self.glide, self.stiffness = Glide(), FULL
        self.q_measured, self._plan, self._was_held = None, None, False
        self._grab, self._held_share = None, 0.0  # the plan at the grab, the slider as the held arm follows it
        self.residual = Admittance(**{
            **{k: STEER[k] for k in ('damping', 'deadband', 'cutoff', 'max_rate', 'max_offset')},
            'decay': float('inf'),
        })
        self._damping = self.residual.damping / MAX_SOFTNESS  # at K = 100
        self._names = joint_names(arm)
        ns = f'/robot/limb/{arm}/'
        self._command = node.create_publisher(UInt32, ns + 'command_stiffness', 1)
        self._suppress_zero_g = node.create_publisher(Empty, ns + 'suppress_cuff_interaction', 1)
        self._suppress_held = [
            node.create_publisher(Empty, ns + topic, 1)
            for topic in ('suppress_contact_safety', 'suppress_collision_avoidance')
        ]
        node.create_subscription(SEAJointState, ns + 'gravity_compensation_torques', self._on_joints, 10)
        node.create_timer(PERIOD, self._tick)
        for name, value, low, high in (('stiffness', 0.0, 0.0, 1.0), ('return_time', RETURN_TIME, 0.5, 10.0)):
            span = FloatingPointRange(from_value=low, to_value=high, step=0.0)
            node.declare_parameter(name, value, ParameterDescriptor(floating_point_range=[span]))
        self.share, self.return_time = 0.0, RETURN_TIME
        node.add_on_set_parameters_callback(self._on_parameters)

    @property
    def active(self):
        """A squeeze softens the arm now, rather than giving zero-g: a plan plays, the slider is below its top."""
        return self.stream.active and self.share < 1.0

    @property
    def held(self):
        return self.active and self.cuff.squeezed

    def live(self, q_measured):
        return self.active

    def reset(self):
        self.glide.offset, self._plan, self._was_held = np.zeros(7), None, False
        self.residual.offset[:] = 0.0

    def __call__(self, dt, q_plan):
        held = self.held
        if self._was_held and not held and self.q_measured is not None:
            self.glide.seed(self.q_measured, q_plan)
            self.residual.offset[:] = 0.0
        if held and not self._was_held:  # nothing withheld yet at the grab, so the share starts at the slider
            self._grab, self._held_share = np.array(q_plan, float), min(max(self.share, 0.0), 1.0)
        self._was_held = held
        self._plan = np.array(q_plan, float)  # read from the teleop's thread for tcp_offset
        if not held:
            return self.glide.step(dt, self.return_time).copy(), np.zeros(7)
        share = min(max(self.share, 0.0), 1.0)
        self._held_share += np.clip(share - self._held_share, -SHARE_RATE * dt, SHARE_RATE * dt)
        self.residual.damping = self._damping * self.stiffness / FULL
        withheld = self._held_share * (self._plan - self._grab)  # the policy's motion kept from the arm
        return self.residual.step(dt, True)[0] - withheld, np.zeros(7)

    def tcp_offset(self, tcp):
        """The correction as a TCP offset (6,), in a VR nudge's format, from the plan's TCP: held, to the arm's
        measured TCP (where the hand took it is what the policy must learn); gliding home, to the setpoint's;
        zeros otherwise. `tcp(q)` gives (position, rotation matrix) at joints q."""
        held, q_plan = self.held, self._plan
        if q_plan is None or (not held and not self.glide.offset.any()) or self.q_measured is None:
            return np.zeros(6)
        (p0, R0), (p1, R1) = tcp(q_plan), tcp(self.q_measured if held else q_plan + self.glide.offset)
        return np.r_[p1 - p0, Rotation.from_matrix(R1 @ R0.T).as_rotvec()]

    def _tick(self):
        held = self.held
        wanted = stiffness_percent(self.share) if held else FULL
        before, self.stiffness = self.stiffness, min(wanted, self.stiffness + MAX_RAISE * PERIOD)
        if self.stiffness < FULL or before < FULL:  # sent while below 100, and once on reaching it
            self._command.publish(UInt32(data=int(round(self.stiffness))))
        if self.active:
            self._suppress_zero_g.publish(Empty())
        if held:
            for publisher in self._suppress_held:
                publisher.publish(Empty())

    def _on_joints(self, msg):
        i = [msg.name.index(name) for name in self._names]
        self.q_measured = np.array(msg.actual_position)[i]
        effort = np.array(msg.actual_effort)[i] - np.array(msg.gravity_model_effort)[i]
        self.residual.measure(effort, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, self.held)

    def _on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'stiffness':
                self.share = float(parameter.value)
            elif parameter.name == 'return_time':
                self.return_time = float(parameter.value)
            else:
                continue
            self.node.get_logger().info(f'{parameter.name} {parameter.value:.2f}')
        return SetParametersResult(successful=True)
