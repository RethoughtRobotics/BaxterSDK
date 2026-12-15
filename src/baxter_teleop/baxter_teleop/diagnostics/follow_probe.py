"""Try the follow sliders on a held pose, before any policy: how soft does the arm get, and does it stay
calm. Follow is explained in inputs/steer.py.

    python -m baxter_teleop.diagnostics.follow_probe --arm left
    ros2 run rqt_reconfigure rqt_reconfigure     (follow_probe: steer_follow_arm, steer_follow_wrist)
    python -m baxter_teleop.diagnostics.follow_probe --hold   (the plain hold: no follow, no admittance)
    python -m baxter_teleop.diagnostics.follow_probe --chase 3   (the setpoint chases the arm while held)
    python -m baxter_teleop.diagnostics.follow_probe --circle 0.05   (the plan circles; feel the sliders against it)
    python -m baxter_teleop.diagnostics.follow_probe --circle 0.05 --authority   (one slider: stiff to zero-g)

With --authority the follow loop is held off and one live parameter, authority (0 to 1), sets how the arm feels
while the cuff is squeezed (inputs/authority.py): 0 stiff on the plan, 1 Baxter's zero-g, in between Baxter's own
stiffness from 100 down to 20 %. Let go and the plan takes the arm back. Published on /follow_probe/authority.
A joint over 2 rad/s ends it. Stiffness goes back to 100 on exit.

With --chase G the held setpoint moves toward the measured joints at G per second times the deflection
(a 3 mrad deadzone keeps a free arm still): the arm goes where the hand pushes it, at a speed set by the
push, and stays where it is left. Zero-g stays suppressed. G starts the live parameters chase_gain_arm
(s0 to e1) and chase_gain_wrist (w0 to w2, WRIST_RATIO times G):
    ros2 param set /follow_probe chase_gain_wrist 40.0

With --hold the setpoint never moves: what the push does to the arm is the position hold's own give, and
the samples' joints minus q0 is that deflection. The same is published live as /follow_probe/deflection
(JointState: position the deflection in mrad, effort the hand torque), for a live plot (rqt_plot).

The cuff's buttons drive the gripper as in the teleop (dash closes, circle opens).

Plays the pose the arm is in through the stream a plan plays through, so a squeeze keeps position control.
Nothing else may command the arm: stop the teleop first. Squeeze the cuff, push, and raise a slider a little
at a time. Letting go takes the share off, so let go at the first buzz. Stops on Ctrl-C, on Baxter's contact
safety, or when the arm leaves its setpoint; the arm then returns to its normal position hold. Saves the
samples: time, squeezed, shares of s0 and w0, joints (7), hand torque (7), the setpoint (7), authority a,
stiffness (%).
"""

import argparse
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, UInt32

import baxter_interface

from ..inputs.authority import FULL, Authority, Glide
from ..inputs.cuff import Cuff
from ..inputs.steer import CuffSteer, deadzone
from ..outputs.raw_position import JointCommandPublisher
from ..outputs.replay_stream import ReplayStream
from ..settings import STEER, joint_names
from ..teleop import Teleop

RATE = 100.0  # Hz, of the samples
CHASE_DEADZONE = np.array(STEER['chase_deadzone'], float)
CHASE = {'chase_gain_arm': slice(0, 4), 'chase_gain_wrist': slice(4, 7)}  # 1/s, live parameters
WRIST_RATIO = float(STEER['chase_gain_wrist']) / float(STEER['chase_gain_arm'])
SPIN_WAIT = 0.1  # s, of the executor's own thread


class Pose:
    """A trajectory that stays at q, moving at qd when the chase moves it: the velocity goes out with the
    setpoint, so the joint controllers and the inverse dynamics feedforward move with the arm instead of
    braking it (a setpoint at rest brakes every motion of the arm)."""

    def __init__(self, q):
        self.q, self.qd = q, np.zeros(7)

    def __call__(self, t):
        return self.q, self.qd, np.zeros(7)


class Circle:
    """A plan that circles around q0 on s0 (sideways) and s1 (up and down), `radius` rad, one turn per
    `period` s, so the follow share can be felt against a moving plan rather than a held pose. The radius
    eases in over RAMP s (smoothstep) so the arm starts without a jerk. `q` is the plan's newest point."""

    RAMP = 2.0  # s
    JOINTS = (0, 1)  # s0, s1

    def __init__(self, q0, radius, period):
        self.q0, self.q, self.radius, self.w = q0.copy(), q0.copy(), radius, 2 * np.pi / period

    def __call__(self, t):
        u = min(max(t / self.RAMP, 0.0), 1.0)
        s, ds = 3 * u**2 - 2 * u**3, (6 * u - 6 * u**2) / self.RAMP if u < 1.0 else 0.0
        a, da = self.radius * s, self.radius * ds
        sin, cos = np.sin(self.w * t), np.cos(self.w * t)
        offset = np.array([a * sin, a * (1 - cos)])
        rate = np.array([da * sin + a * self.w * cos, da * (1 - cos) + a * self.w * sin])
        q, qd = self.q0.copy(), np.zeros(7)
        q[list(self.JOINTS)], qd[list(self.JOINTS)] = self.q0[list(self.JOINTS)] + offset, rate
        self.q = q
        return q, qd, np.zeros(7)


class AuthorityOutput:
    """The authority slider as a live parameter, its stiffness sent to the arm (inputs/authority.py)."""

    RESTORE_REPEATS = 5
    SPEED_CUTOFF = 10.0  # Hz, of the joint speed the guard reads

    def __init__(self, node, arm):
        self.law, self.speed, self.q, self.node = Authority(), 0.0, None, node
        self.stiffness = node.create_publisher(UInt32, f'/robot/limb/{arm}/command_stiffness', 10)
        self.share = node.create_publisher(Float64, '/follow_probe/authority', 10)
        span = FloatingPointRange(from_value=0.0, to_value=1.0, step=0.0)
        node.declare_parameter('authority', self.law.share, ParameterDescriptor(floating_point_range=[span]))
        back = FloatingPointRange(from_value=0.5, to_value=10.0, step=0.0)
        node.declare_parameter('return_time', self.law.return_time, ParameterDescriptor(floating_point_range=[back]))
        node.declare_parameter('stop', False)  # follow_sliders' STOP: end the probe, stiffness back to 100
        node.add_on_set_parameters_callback(self._on_parameters)

    def _on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'authority':
                self.law.share = float(parameter.value)
            elif parameter.name == 'return_time':
                self.law.return_time = float(parameter.value)
        return SetParametersResult(successful=True)

    def step(self, dt, q, held):
        """(stiffness %, zero_g) one period on, sent to the arm."""
        if self.q is not None and dt > 0:
            speed = float(np.abs(q - self.q).max()) / dt
            self.speed += (speed - self.speed) * dt / (dt + 1.0 / (2 * np.pi * self.SPEED_CUTOFF))
        self.q = q.copy()
        stiffness, zero_g = self.law.step(dt, held, self.speed)
        if self.law.tripped:
            self.node.get_logger().warning(f'Authority off: a joint at {self.speed:.1f} rad/s', throttle_duration_sec=1)
        self.stiffness.publish(UInt32(data=int(round(stiffness))))
        self.share.publish(Float64(data=self.law.share if held else 0.0))
        return stiffness, zero_g

    def restore(self):
        for _ in range(self.RESTORE_REPEATS):
            self.stiffness.publish(UInt32(data=FULL))


class GlidedSteer:
    """The stream's offset with --authority: the glide's alone. The steer still runs, for the cuff and its contact
    handling, but its admittance and follow offsets are dropped: they move the target while the cuff is held, so at
    release the first setpoint landed 30 to 70 mrad from the arm as K climbed, a 12 N m kick (16:41)."""

    def __init__(self, steer, glide):
        self.steer, self.glide = steer, glide

    def __call__(self, dt, q_plan):
        self.steer(dt, q_plan)
        return self.glide.offset.copy(), np.zeros(7)

    def reset(self):
        self.steer.reset()
        self.glide.offset = np.zeros(7)


def electric_gripper(node, arm):
    """The arm's electric gripper, calibrated and at the teleop's speed, or None (none fitted, or another type)."""
    try:
        gripper = baxter_interface.Gripper(arm, node=node)
    except Exception as exc:  # the SDK raises a bare Exception when no gripper answers
        print(f'No gripper control: {exc}', flush=True)
        return None
    if gripper.type() != 'electric':
        print(f'No gripper control: a {gripper.type()} gripper', flush=True)
        return None
    gripper.set_velocity(Teleop.GRIPPER_VELOCITY)
    if not gripper.calibrated():
        print('Calibrating the gripper (it opens and closes once).', flush=True)
        gripper.calibrate()
    return gripper


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--arm', default='left', choices=('left', 'right'))
    p.add_argument('--out', type=Path, default=Path('follow_probe.npz'))
    p.add_argument('--hold', action='store_true', help='a plain position hold: follow share 0, admittance off')
    p.add_argument(
        '--authority',
        action='store_true',
        help="graded authority through Baxter's stiffness (inputs/authority.py) instead of following",
    )
    p.add_argument(
        '--no-trip',
        action='store_true',
        help='do not end on a joint far from its setpoint: for a softened arm (stiffness_slider), which leaves it',
    )
    p.add_argument('--chase', type=float, default=None, metavar='GAIN', help='1/s: the held setpoint chases the arm')
    p.add_argument('--circle', type=float, default=None, metavar='RAD', help='circle s0 and s1 with this radius')
    p.add_argument('--period', type=float, default=4.0, help='s per turn of --circle')
    args = p.parse_args()
    if args.circle is not None and (args.chase is not None or not 0 < args.circle <= 0.1):
        p.error('--circle takes a radius in (0, 0.1] rad and no --chase')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C must still reach the arm's hold
    node = Node('follow_probe')
    limb = baxter_interface.Limb(args.arm, node)
    names = joint_names(args.arm)
    clock = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731
    stream = ReplayStream(JointCommandPublisher(node, args.arm, names, limb.joint_names()), clock)
    steer = stream.offset = CuffSteer(node, args.arm, Cuff(node, args.arm), stream)
    glide = Glide()
    if args.authority:  # the setpoint is the plan plus the steer's offset plus the glide's
        stream.offset = GlidedSteer(steer, glide)
    authority = AuthorityOutput(node, args.arm) if args.authority else None
    if args.no_trip or args.authority:  # a softened arm leaves its setpoints by design
        steer.max_error = np.inf
    if args.hold or args.chase is not None or args.authority:
        steer.follow.share[:] = 0.0
        steer.admittance.damping[:] = np.inf
    if args.chase is not None:
        node.declare_parameter('chase_gain_arm', args.chase)
        node.declare_parameter('chase_gain_wrist', WRIST_RATIO * args.chase)
    deflection = node.create_publisher(JointState, '/follow_probe/deflection', 10)
    gripper = electric_gripper(node, args.arm)  # before the spin thread: the SDK's waits spin the node themselves
    # Its own thread: following acts on the newest joint angles and the sliders need the parameter services,
    # and one callback per wait (rclpy.spin_once) falls behind Baxter's state topics.
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    running = threading.Event()
    running.set()

    def spin():
        while running.is_set():
            executor.spin_once(timeout_sec=SPIN_WAIT)

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()
    while steer.q_measured is None:
        time.sleep(SPIN_WAIT)
    q0 = steer.q_measured.copy()
    samples, start = [], time.monotonic()
    pose = Pose(q0.copy()) if args.circle is None else Circle(q0, args.circle, args.period)
    stream.play(pose, clock())
    stream.start()
    what = 'Holding this pose' if args.circle is None else f'Circling ({args.circle} rad, {args.period} s per turn)'
    print(f'{what}. Squeeze, push, raise the sliders slowly. Ctrl-C to stop.', flush=True)
    try:
        last, was_held = time.monotonic(), False
        while steer.active and not (authority and node.get_parameter('stop').value):
            steer.live(steer.q_measured)
            action = steer.cuff.take_button()  # the cuff's buttons, as in the teleop: dash closes, circle opens
            if action is not None and gripper is not None and gripper.ready():
                (gripper.close if action == 'close' else gripper.open)()
            now = time.monotonic() - start
            dt, last = time.monotonic() - last, time.monotonic()
            if authority:  # the follow loop stays off whatever its parameters say: on a low K it ran away
                steer.follow.share[:], steer.follow.feedforward = 0.0, 0.0
                zero_g_mode = authority.law.share >= 1.0 and authority.law.native_zero_g
                hold = steer.active and (steer.cuff.closed if zero_g_mode else steer.held)
                in_zero_g = hold and zero_g_mode
                if in_zero_g:  # Baxter's zero-g alone: nothing sent, nothing fed back
                    stream.paused = True
                elif stream.paused:  # out of zero-g: resume from the arm's pose and glide home from there
                    glide.seed(steer.q_measured, pose.q)
                    stream.resume(steer.q_measured)
                elif was_held and not hold:  # let go in the stiffness band: catch where the arm is, glide home
                    glide.seed(steer.q_measured, pose.q)
                glide.step(dt, authority.law.return_time)
                was_held = hold
                stiffness, steer.allow_zero_g = authority.step(dt, steer.q_measured, hold)
                a = authority.law.share if hold else 0.0
            else:
                a, stiffness = 0.0, FULL
            if args.chase is not None:
                gain = np.zeros(7)
                for name, joints in CHASE.items():
                    gain[joints] = node.get_parameter(name).value
                rate = gain * deadzone(steer.q_measured - pose.q, CHASE_DEADZONE) if steer.held else np.zeros(7)
                pose.q, pose.qd = pose.q + rate * dt, rate
            samples.append([
                now,
                steer.held,
                *steer.follow.share[[0, 4]],
                *steer.q_measured,
                *steer.hand_torque(),
                *pose.q,
                a,
                stiffness,
            ])
            sample = JointState(
                name=names, position=(1e3 * (steer.q_measured - pose.q)).tolist(), effort=steer.hand_torque().tolist()
            )
            sample.header.stamp = node.get_clock().now().to_msg()
            deflection.publish(sample)
            time.sleep(1.0 / RATE)
    except KeyboardInterrupt:
        pass
    finally:
        print('Stopped: contact safety' if steer.contact else 'Stopped', flush=True)
        if authority:
            authority.restore()
        stream.close()
        limb.exit_control_mode()
        running.clear()
        spinner.join(timeout=1.0)
    np.savez(args.out, samples=np.array(samples), q0=q0)
    print(f'Samples: {args.out.resolve()}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
