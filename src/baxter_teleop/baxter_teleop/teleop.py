"""Teleop of one Baxter arm: servo its TCP toward a target pose, through differential IK.

Each control cycle a target (inputs/: keyboard, VR, a policy through VRTarget) gives a
base-frame TCP twist toward its goal, the IK (differential_ik.py) turns it into joint velocities,
and an output stage (outputs/) sends them to the arm. `python -m baxter_teleop` runs it (cli.py).
"""

import os
import sys
import time

import numpy as np
import rclpy
from baxter_core_msgs.msg import JointCommand
from rclpy.executors import SingleThreadedExecutor, TimeoutException
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty

import baxter_interface
from baxter_external_devices.getch import getch
from baxter_interface.speed_gate import JC_VELOCITY

from .differential_ik import BoundedLeastSquaresIK
from .inputs.cuff import Cuff
from .inputs.keyboard import KeyboardTarget, twist_from_key
from .inputs.vr import VRController
from .kinematics import ArmKinematics
from .outputs.raw_position import JointCommandPublisher, TorqueTargetPublisher, WhileHeld, start_raw_position_output
from .outputs.replay_stream import ReplayStream
from .outputs.velocity import VelocityOutput
from .safety import CommandValidator, RobotCollisionGuard
from .settings import DEFAULTS, LIMITS, TCP_OFFSET, joint_names, servo_feedback_for
from .telemetry import Telemetry

ESC = '\x1b'


class Teleop:
    """Servo one Baxter arm's TCP toward a target pose from any input (keyboard, VR, a policy).

    output       'velocity': the IK velocity, ramped, in VELOCITY_MODE. 'raw' / 'raw_id': the IK
                 velocity is the target of a jerk-limited setpoint streamed in RAW_POSITION_MODE,
                 raw_id with inverse dynamics feedforward (outputs/raw_position.py). 'replay': no
                 IK; a plan input's joint trajectory is streamed as replay plays a demo
                 (outputs/replay_stream.py, raw position with inverse dynamics). Raw modes bypass
                 Baxter's collision avoidance.
    Defaults come from config/teleop.yaml (settings.DEFAULTS).

    servo_feedback  what the pose servo and IK close on (None: settings.servo_feedback_for). 'measured': the arm's joint states.
                 'setpoint': the raw output's own setpoint (raw/raw_id only), so the Cartesian loop
                 is purely kinematic and cannot hunt on joint friction; Baxter's joint loop (with
                 inverse dynamics) tracks the setpoint.
    posture_gain (1/s) pulls the spare DOF (elbow swing) toward untuck without moving the hand.
    joint_accel_scale  scales every use of the joint acceleration limits: the IK's braking toward
                 joint limits, the velocity ramp, and the raw setpoint (whose jerk limit follows).
    """

    torque = False  # see __init__

    KEY_SPEEDS = (0.20, 0.8)  # keyboard TCP speeds (m/s, rad/s)
    # VR servo speed caps (m/s, rad/s): high enough not to clip normal hand motion while
    # the joint velocity limits remain active.
    VR_SPEEDS = (DEFAULTS['vr_linear_speed'], DEFAULTS['vr_angular_speed'])
    # After a position-mode move Baxter ignores velocity commands briefly (~1.4-1.9 s); wait
    # that out at home.
    HOME_SETTLE = 2.0  # s
    GRIPPER_VELOCITY = 80.0  # % of the electric gripper's max speed (SDK default 50)
    DT = 0.01  # s: the key read timeout each cycle, and the IK's step

    def __init__(
        self,
        arm='right',
        node=None,
        output=DEFAULTS['output'],
        posture_gain=DEFAULTS['posture_gain'],
        joint_accel_scale=DEFAULTS['joint_accel_scale'],
        servo_feedback=None,
        frame='base',
        tcp_offset=None,
        linear_speed=None,
        angular_speed=None,
        key_hold_initial=0.55,
        key_hold_repeat=0.10,
        max_linear_velocity=1.40,
        max_angular_velocity=14.00,
        max_linear_delta=0.020,
        max_angular_delta=0.200,
        max_delta_jump=0.300,
        gripper_step=2.0,
        torque=False,
        suppress_collision_avoidance=False,
    ):
        """`torque`: the raw output's setpoints go to /robot/limb/{arm}/torque_target for the robot-side torque
        loop (torque_executor.py in the baxter-zenoh bridge container), which owns the arm and the cuff: the teleop never commands Baxter."""
        if arm not in ('left', 'right'):
            raise ValueError("arm must be 'left' or 'right'")
        if frame not in ('tool', 'base'):
            raise ValueError("frame must be 'tool' or 'base'")
        if output not in ('velocity', 'raw', 'raw_id', 'replay'):
            raise ValueError("output must be 'velocity', 'raw', 'raw_id' or 'replay'")
        servo_feedback = servo_feedback_for(output, servo_feedback)
        if servo_feedback not in ('measured', 'setpoint'):
            raise ValueError("servo_feedback must be 'measured' or 'setpoint'")
        if servo_feedback == 'setpoint' and output == 'velocity':
            raise ValueError("servo_feedback='setpoint' needs a streamed raw output (--output raw or raw_id)")
        self.arm, self.frame, self.output, self.servo_feedback = arm, frame, output, servo_feedback
        self.dt = self.DT
        self.joint_names = joint_names(arm)
        self.home = baxter_interface.settings.UNTUCK_POSITIONS[arm]

        self.node = node or rclpy.create_node(f'{arm}_arm_ee_teleop')
        self.torque = torque
        # Private executor owned by this Teleop instance so wait_for / spin_once never contend
        # with other nodes or pollute rclpy's global executor.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.limb = baxter_interface.Limb(arm, node=self.node)
        self.limb.set_joint_position_speed(1.0)
        self._suppress_pub = None
        self._suppress_timer = None
        if suppress_collision_avoidance:
            self._suppress_pub = self.node.create_publisher(Empty, f'/robot/limb/{arm}/suppress_collision_avoidance', 1)
            self._suppress_timer = self.node.create_timer(0.1, lambda: self._suppress_pub.publish(Empty()))
            self.node.get_logger().warn(f'Collision avoidance suppressed on {arm} arm while teleop runs')
        self.key_source = getch if sys.stdin.isatty() else (lambda timeout: time.sleep(max(timeout, 0.0)))
        self.telemetry = Telemetry(self.node, arm, self.joint_names)
        self.gripper = self._connect_gripper(arm)  # baxter_interface.Gripper, or None without one
        self.gripper_step = float(gripper_step)  # % per [ or ] keypress
        self.drive_gripper = True  # False (--no-gripper): the VR trigger and going home leave it to the cuff buttons
        self.binary_gripper = None  # B (--binary-gripper): open at or below B, closed at or above 1 - B
        self._gripper_target = None  # last commanded opening (%), where a key step starts from
        self._vr = None  # inputs.vr.VRController while VR teleop runs

        self.kinematics = ArmKinematics(arm)
        # The TCP offset in the wrist frame: teleop.yaml's tcp.offset, or [0, 0, tcp_offset] if given.
        offset = TCP_OFFSET if tcp_offset is None else [0.0, 0.0, float(tcp_offset)]
        if offset == 'measured':  # the robot's endpoint, which includes the fitted gripper and fingers
            self.kinematics.measure_tcp_offset(self.node, self.limb, self._current_q, executor=self.executor)
        elif offset != 'urdf':  # 'urdf': ArmKinematics starts at the URDF gripper frame
            offset = np.asarray(offset, dtype=np.float32)
            if offset.shape != (3,):
                raise ValueError(f"tcp offset must be 'measured', 'urdf' or [x, y, z], got {offset.tolist()}")
            self.kinematics.tcp_offset = offset

        self.ik = BoundedLeastSquaresIK(
            dt=self.dt,
            damping=0.1,
            singular_threshold=0.1,
            max_joint_velocity=6.0,
            posture=self.home,
            posture_gain=posture_gain,
        )
        self.joint_velocity_limits = np.asarray(LIMITS.velocity, dtype=np.float32)
        self.joint_acceleration_limits = float(joint_accel_scale) * np.asarray(LIMITS.acceleration, dtype=np.float32)
        self.joint_position_limits = (
            np.asarray(LIMITS.position_low, dtype=np.float32),
            np.asarray(LIMITS.position_high, dtype=np.float32),
        )
        self.velocity_output = VelocityOutput(self.limb, self.joint_names, self.joint_acceleration_limits, self.dt)
        self.raw_output = None
        self._release_hold_until = (
            0.0  # brief post-cuff hold (--input plan --torque) before handing off to position mode
        )
        self._wall_active = False
        self._wall_until = 0.0
        self._wall_suppressed_at = 0.0
        self._wall_cmd_pub = None
        self._wall_suppress_pubs = ()
        # With `torque`, a played plan (output 'replay') stays in position mode, which carries any payload, and
        # goes to the torque loop only while the cuff is held; any other output goes to the torque loop throughout.
        self.torque_when_held = torque and output == 'replay'
        if output == 'replay':
            send = JointCommandPublisher(self.node, arm, self.joint_names, self.limb.joint_names())
            if torque:
                torque_send = TorqueTargetPublisher(self.node, arm, ArmKinematics(arm))
                # No debounce: unheld, torque mode cannot carry a payload, so position takes over at once.
                send = WhileHeld(
                    send,
                    torque_send,
                    lambda: self._cuff is not None and self._cuff.held,
                    self._current_q,
                    np.array([JC_VELOCITY[name.rsplit('_', 1)[-1]] for name in self.joint_names]),
                    yield_to=lambda: self._wall_active,
                )
                self._while_held, self._release_hold_until = send, 0.0
            self.raw_output = ReplayStream(send, lambda: self.node.get_clock().now().nanoseconds * 1e-9)
            self.raw_output.guard = RobotCollisionGuard(arm)
            self.raw_output.start()
        elif output != 'velocity':
            self.raw_output = start_raw_position_output(
                self.node,
                arm,
                self.joint_names,
                self.limb.joint_names(),
                self.joint_velocity_limits,
                self.joint_acceleration_limits,
                *self.joint_position_limits,
                inverse_dynamics=output == 'raw_id',
                send=TorqueTargetPublisher(self.node, arm, ArmKinematics(arm)) if torque else None,
            )
            self.raw_output.guard = RobotCollisionGuard(arm)
            if torque:  # the setpoint must not follow the measured arm: the torque loop would push it on
                self.raw_output.max_lead = np.inf
        self._guard = RobotCollisionGuard(arm) if output != 'velocity' else None
        self._guard_warn_at = -np.inf
        if self._guard is not None or (
            self.raw_output is not None and isinstance(self.raw_output.guard, RobotCollisionGuard)
        ):
            other_arm = 'right' if arm == 'left' else 'left'
            self._other_joint_names = joint_names(other_arm)
            other_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._other_joint_sub = self.node.create_subscription(
                JointState, '/robot/joint_states', self._on_other_joint_states, other_qos
            )
            if self._guard is not None:
                ns = f'/robot/limb/{arm}/'
                self._wall_cmd_pub = self.node.create_publisher(JointCommand, ns + 'joint_command', other_qos)
                self._wall_suppress_pubs = tuple(
                    self.node.create_publisher(Empty, ns + topic, 1)
                    for topic in ('suppress_cuff_interaction', 'suppress_contact_safety')
                )

        # A terminal cannot see key release, so a key stays active for a hold window after
        # each character. The first window covers the OS auto-repeat delay (500 ms default).
        self.key_hold_initial = float(key_hold_initial)
        self.key_hold_repeat = float(key_hold_repeat)
        default_linear, default_angular = self.KEY_SPEEDS
        self.linear_speed = default_linear if linear_speed is None else float(linear_speed)
        self.angular_speed = default_angular if angular_speed is None else float(angular_speed)
        self.validator = CommandValidator(
            dt=self.dt,
            max_linear_velocity=max_linear_velocity,
            max_angular_velocity=max_angular_velocity,
            max_linear_delta=max_linear_delta,
            max_angular_delta=max_angular_delta,
            max_delta_jump=max_delta_jump,
        )
        self._cuff = None  # inputs.cuff.Cuff while VR teleop runs
        self._gripper_reset_at = -np.inf  # monotonic time of the last automatic gripper reset
        self._home_requested = False

    def _connect_gripper(self, arm):
        try:
            gripper = baxter_interface.Gripper(arm, node=self.node)
        except Exception as exc:
            self.node.get_logger().warn(f'Gripper control unavailable: {exc}')
            return None
        if gripper.type() != 'electric':
            self.node.get_logger().info(f'Gripper control only supports electric grippers; detected {gripper.type()}.')
            return gripper
        gripper.set_velocity(self.GRIPPER_VELOCITY)
        if gripper.calibrated():
            self._gripper_target = float(gripper.position())
        else:
            self.node.get_logger().info('Gripper is not calibrated; press G before using the gripper keys.')
        return gripper

    @property
    def _gripper_ready(self):
        return self.gripper is not None and self.gripper.type() == 'electric' and self.gripper.calibrated()

    def _command_gripper(self, opening):
        """Command the opening (%: 0 closed, 100 open), if the gripper is ready."""
        if self._gripper_ready:
            self.gripper.command_position(opening, block=False)
            self._gripper_target = float(opening)

    def _step_gripper(self, direction):
        """Open (+1) or close (-1) by one keyboard step from the last command."""
        if not self._gripper_ready:
            self.node.get_logger().warn('The gripper is unavailable or not calibrated (press G).')
            return
        start = self._gripper_target if self._gripper_target is not None else float(self.gripper.position())
        self._command_gripper(float(np.clip(start + direction * self.gripper_step, 0.0, 100.0)))

    def _calibrate_gripper(self):
        if self.gripper is not None and self.gripper.calibrate(block=True):
            self._gripper_target = float(self.gripper.position())

    @property
    def tcp_offset(self):
        return self.kinematics.tcp_offset

    def _spin_pending(self):
        """Run every callback that is ready now. One per cycle (rclpy.spin_once) falls behind the
        VR target, trigger, joint states and endpoint state together, and the servo then acts on
        joint angles 0.1-0.3 s old, which on the real arm's lag makes the loop unstable. Each wait
        takes one message per subscription, so wait again until a wait finds nothing."""
        ran = True
        while ran:
            ran = False
            try:
                while True:
                    handler, _, _ = self.executor.wait_for_ready_callbacks(timeout_sec=0.0)
                    handler()
                    handler.result()  # raise any exception from the callback
                    ran = True
            except TimeoutException:
                pass

    def _read_key(self):
        key = self.key_source(timeout=self.dt)
        if key is not None:
            self.telemetry.key(key)
        return key

    def _current_q(self):
        """The arm's measured joint angles, in joint order."""
        angles = self.limb.joint_angles()
        return np.array([angles[name] for name in self.joint_names], dtype=np.float32)

    def _current_qd(self):
        """The arm's measured joint velocities, in joint order."""
        if not hasattr(self.limb, 'joint_velocities'):
            return np.zeros(len(self.joint_names), dtype=np.float32)
        vels = self.limb.joint_velocities()
        return np.array([vels.get(name, 0.0) for name in self.joint_names], dtype=np.float32)

    def _guard_cuff(self, q_meas):
        """Apply a passive repulsive torque wall while kinesthetic cuff guiding enters a collision margin."""
        if self._guard is None or self._cuff is None or self._wall_cmd_pub is None:
            return
        now = time.monotonic()
        if self._cuff.held:
            tau, pair = self._guard.repulsive_torque(q_meas, self._current_qd())
            if pair is not None:
                self._wall_active = True
                self._wall_until = now + 0.25
                self._wall_cmd_pub.publish(
                    JointCommand(mode=JointCommand.TORQUE_MODE, command=tau.tolist(), names=list(self.joint_names))
                )
                if now - self._wall_suppressed_at > 0.05:
                    self._wall_suppressed_at = now
                    for pub in self._wall_suppress_pubs:
                        pub.publish(Empty())
                if now - self._guard_warn_at > 2.0:
                    self._guard_warn_at = now
                    self.node.get_logger().warn(f'Kinesthetic collision wall: {pair}')
            elif now < self._wall_until:
                self._wall_active = False
                self._wall_cmd_pub.publish(
                    JointCommand(
                        mode=JointCommand.TORQUE_MODE,
                        command=[0.0] * len(self.joint_names),
                        names=list(self.joint_names),
                    )
                )
            else:
                self._wall_active = False
        elif self._wall_active or now < self._wall_until:
            self._wall_active = False
            self._wall_until = 0.0
            if now >= self._release_hold_until:
                self.limb.set_joint_positions(self.limb.joint_angles())

    def _servo_q(self, q_meas):
        """Configuration the servo and IK close on: the raw setpoint with servo_feedback='setpoint'
        while it streams, else the measured arm (also for the first cycle of a stroke, which the
        setpoint then starts from)."""
        if self.servo_feedback == 'setpoint' and self.raw_output is not None:
            q_set = self.raw_output.position
            if q_set is not None:
                return q_set.astype(np.float32)
        return q_meas

    def _on_other_joint_states(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if not all(n in index for n in self._other_joint_names):
            return
        q_other = [msg.position[index[n]] for n in self._other_joint_names]
        if self._guard is not None:
            self._guard.set_other_arm(q_other)
        if self.raw_output is not None and isinstance(self.raw_output.guard, RobotCollisionGuard):
            self.raw_output.guard.set_other_arm(q_other)

    def command_twist(self, v_ee):
        """Command joint velocities realizing the base-frame TCP twist v_ee."""
        q_meas = self._current_q()
        q = self._servo_q(q_meas)
        qdot_ik = self.ik.joint_velocity(
            q=q,
            jacobian=self.kinematics.jacobian(q),
            v_ee=self.kinematics.wrist_twist(q, v_ee, 'base'),
            joint_velocity_limits=self.joint_velocity_limits,
            joint_position_limits=self.joint_position_limits,
            joint_acceleration_limits=self.joint_acceleration_limits,
        )
        clipped_pair = None
        if self._guard is not None:
            qdot_ik, clipped_pair = self._guard.project(q, qdot_ik, self.dt)
            if clipped_pair is not None:
                now = time.monotonic()
                if now - self._guard_warn_at > 2.0:
                    self._guard_warn_at = now
                    self.node.get_logger().warn(f'Collision guard projecting away from {clipped_pair}')
        if self.raw_output is not None:  # the setpoint generator limits acceleration and jerk itself
            self.raw_output.command(qdot_ik, q_meas)
            sent = self.raw_output.velocity
        else:
            sent = self.velocity_output.command(qdot_ik)
        self.telemetry.cycle(v_ee, 'base', q_meas, qdot_ik, sent)
        return clipped_pair is not None

    def _hold(self):
        """Stop the raw setpoint stream, if any, and put the arm on position hold where it is."""
        if self.raw_output is not None:
            self.raw_output.stop()
        if not self.torque or self.torque_when_held:
            self.limb.exit_control_mode()

    def go_home(self):
        """Open the gripper (if enabled) and move to the untuck pose (as tuck_arms -u) with a slow,
        blocking move."""
        self._hold()
        if self.torque:
            time.sleep(0.2)  # the torque loop lets go after 0.1 s without a target
        if self.drive_gripper and self._gripper_ready:
            self._command_gripper(100.0)
            if self._vr is not None:  # the trigger filter restarts open
                self._vr.restart_opening(100.0)
        self.node.get_logger().info('Moving to the untuck pose...')
        self.limb.set_joint_position_speed(0.3)
        try:
            reached = self.limb.move_to_joint_positions(dict(zip(self.joint_names, self.home)), timeout=15.0)
        finally:
            self.limb.set_joint_position_speed(1.0)
        zero = {name: 0.0 for name in self.joint_names}
        end = time.monotonic() + self.HOME_SETTLE
        while time.monotonic() < end:  # hold in velocity mode, so the next stroke moves at once
            self.limb.set_joint_velocities(zero)
            time.sleep(self.dt)
        self.velocity_output.at_rest()
        # Drain queued button callbacks received while blocking so B cannot re-trigger immediately.
        self._spin_pending()
        self._home_requested = False
        if self._vr is not None:
            self._vr.take_b_press()
        if reached:
            self.node.get_logger().info('At the untuck pose.')
        else:
            self.node.get_logger().warning('Did not reach the untuck pose in 15 s: press home again.')

    def _handle_key(self, key):
        """Gripper and home keys, in every input mode; returns whether `key` was one."""
        if key == 'g':
            self._calibrate_gripper()
        elif key == '[':
            self._step_gripper(-1)
        elif key == ']':
            self._step_gripper(+1)
        elif key == 'h':
            self.go_home()
        else:
            return False
        return True

    def spin_target(self, target, on_key=None, on_cycle=None):
        """Servo the TCP to a target pose with velocity commands, for any input: KeyboardTarget,
        VRTarget. target.twist() gives the base-frame twist toward target.goal, or None to hold
        position. The keyboard keeps gripper keys, H (home), SPACE (stop) and ESC; other keys go to
        on_key. on_cycle runs once per control cycle (e.g. the VR gripper) and may return a key to
        act on as if typed (e.g. 'h' for the controller's B button).
        """
        self.limb.set_command_timeout(0.2)
        moving = False
        # Experimental: BAXTER_TELEOP_MAX_HZ caps the control loop's rate (unset: as fast as it runs),
        # to test whether the loop rate, which differs between machines, changes closed-loop behaviour.
        max_hz = float(os.environ.get('BAXTER_TELEOP_MAX_HZ', 0) or 0)
        next_cycle = time.monotonic()
        try:
            while rclpy.ok():
                if max_hz > 0:
                    next_cycle += 1.0 / max_hz
                    time.sleep(max(0.0, next_cycle - time.monotonic()))
                    next_cycle = max(next_cycle, time.monotonic())
                self._spin_pending()
                injected = on_cycle() if on_cycle is not None else None
                key = self._read_key() or injected
                if key == ESC:
                    break
                if key is not None:
                    if key in ('h', ' '):
                        target.reset()
                        moving = False
                    if not self._handle_key(key) and on_key is not None:
                        on_key(key)

                q_meas = self._current_q()
                self._guard_cuff(q_meas)
                tcp_position, tcp_rotation = self.kinematics.tcp(q_meas)
                # /teleop/{arm}/tcp stays the measured TCP; the servo closes on _servo_q().
                self.telemetry.tcp(tcp_position, tcp_rotation)
                if self._cuff is not None and self._cuff.squeezed and not self.torque:
                    # Cuff squeezed: the operator guides the arm in Baxter's zero-g mode. The squeeze
                    # releases the position loop, but the joint controller keeps applying the last
                    # command's torque (in raw_id, the motion's inverse dynamics feedforward) until
                    # the command timeout, which flings the free arm. A position hold at the current
                    # angles replaces that command at once, as at a stroke end; the cuff keeps the
                    # arm in zero-g over it. Then command nothing,
                    # and re-anchor the target so the next stroke or policy step continues from where
                    # the hand leaves the arm instead of pulling it back.
                    if moving:
                        self._hold()
                    target.reset()
                    moving = False
                    continue
                if hasattr(target, 'plan'):  # a timed plan, played as replay plays a demo (no servo, no IK loop)
                    plan = target.plan(q_meas, self.raw_output.position)
                    if target.goal is not None:
                        self.telemetry.goal(target.goal)
                    if plan is not None:
                        self.raw_output.play(*plan)
                        moving, self._release_hold_until = True, 0.0
                    elif (moving or self.raw_output.active) and time.monotonic() >= self._release_hold_until:
                        self._hold()
                        moving, self._release_hold_until = False, 0.0
                    continue
                if self.servo_feedback == 'setpoint':
                    tcp_position, tcp_rotation = self.kinematics.tcp(self._servo_q(q_meas))
                twist = target.twist(tcp_position, tcp_rotation)
                if target.goal is not None:
                    self.telemetry.goal(target.goal)
                if twist is not None:
                    clipped = self.command_twist(twist)
                    if clipped and hasattr(target, 'clamp_lead'):
                        target.clamp_lead(tcp_position)
                    moving = True
                elif moving:
                    self._hold()  # back to position mode holding the current pose
                    moving = False
        finally:
            if moving:
                self._hold()

    def spin(self):
        """Keyboard teleop: held keys move a goal pose that the TCP is servoed onto."""
        print(f'\n{self.arm.capitalize()} arm keyboard teleop ({type(self.ik).__name__})')
        print(f'speed {self.linear_speed:.2f} m/s, {self.angular_speed:.2f} rad/s')
        print(f'{self.frame} frame, TCP offset in wrist frame {np.round(self.tcp_offset, 3)} m')
        print('W/S X, A/D Y, R/F Z, Q/E yaw, Z/C pitch, X/V roll, SPACE stop, ESC quit')
        print('H go to the untuck pose (home)')
        print('[/ ] gripper delta, G calibrate gripper')
        target = KeyboardTarget(
            self.frame,
            self.linear_speed,
            self.angular_speed,
            hold_initial=self.key_hold_initial,
            hold_repeat=self.key_hold_repeat,
        )

        def on_key(key):
            v = twist_from_key(key, self.linear_speed, self.angular_speed)
            if np.any(v) and self.validator.validate(v * self.dt, logger=self.node.get_logger()):
                target.press(key)

        self.spin_target(target, on_key)

    def spin_vr(
        self,
        target,
        trigger_topic,
        b_button_topic,
        home_button=None,
    ):
        """Follow a VR or plan target. The controller's analog trigger sets the gripper opening
        (released open, pulled closed) and its B button sends the arm home (as H), as does the
        robot button home_button (a DigitalIO component, e.g. right_button_ok; every arm's teleop
        listens, so one press homes them all). Guided by hand (cuff squeezed), the cuff's buttons
        drive the gripper. The keyboard keeps gripper/home/ESC."""
        print(f'\n{self.arm.capitalize()} arm VR teleop ({type(self.ik).__name__})')
        print(
            'Touch the trackpad to move, release to stop. A re-anchors. Trigger closes the gripper. '
            'B, H or the right navigator OK home, ESC quit. By hand: squeeze the cuff to move, its '
            'dash/circle buttons close/open'
        )
        binary = self.binary_gripper
        controller = self._vr = VRController(self.node, trigger_topic, b_button_topic, binary=binary)
        if self.gripper is not None and self.gripper.type() == 'electric' and not self.gripper.calibrated():
            self.node.get_logger().info('Calibrating the gripper...')
            self._calibrate_gripper()
        self._home_pub = None
        if home_button:  # Baxter's navigator buttons bounce on release: a press counts 0.2 s after one
            from std_msgs.msg import Empty

            topics = [b_button_topic] if isinstance(b_button_topic, str) else list(b_button_topic or ())
            if topics and (len(topics) == 1 or self.arm == 'right'):
                self._home_pub = self.node.create_publisher(Empty, topics[-1], 10)
            self._home_button = baxter_interface.DigitalIO(home_button, self.node, timeout=0, debounce=0.2)
            self._home_button.state_changed.connect(self._on_home_button)
        self._cuff = Cuff(self.node, self.arm)
        cuff_was_squeezed = cuff_was_held = False

        def on_cycle():
            nonlocal cuff_was_squeezed, cuff_was_held
            if self.torque:
                self.telemetry.steering(self.raw_output.active and (self._cuff.squeezed or not self.torque_when_held))
            squeezed = self._cuff.squeezed
            self._drive_gripper(controller, squeezed, released=cuff_was_squeezed and not squeezed)
            # On release of the cuff Baxter's position hold would pull the arm back to where it was
            # held before. Not streaming (no stroke under way): hold where the hand left it.
            # Torque only while held: released, the plan restarts from where the hand left the arm, in position mode.
            held = self._cuff.held
            if self.torque_when_held and cuff_was_held and not held:
                target.reset()
                if self.raw_output.active:
                    self.raw_output.hold_at(self._current_q())
                    self._while_held.unlatch()
                    self._release_hold_until = time.monotonic() + 0.3
                else:
                    self.limb.set_joint_positions(self.limb.joint_angles())
            elif (
                cuff_was_squeezed
                and not squeezed
                and not self.torque_when_held
                and not target._moving
                and not self.torque
            ):
                target.reset()
                if self.raw_output is not None:
                    self.raw_output.stop()
                self.limb.set_joint_positions(self.limb.joint_angles())
            cuff_was_squeezed, cuff_was_held = squeezed, held
            home = controller.take_b_press() | self._home_requested
            self._home_requested = False
            return 'h' if home else None

        self.spin_target(target, on_cycle=on_cycle)

    def _drive_gripper(self, source, squeezed, released):
        """One cycle of the gripper: the cuff's buttons open or close it fully (also with --no-gripper),
        and the trigger source drives it unless the cuff is squeezed. Squeezed, the cuff owns it: the
        policy runtime echoes every gripper command back as its trigger, so a trigger filter running
        then would chase its own output and stop a button's motion after one step. On release the
        filter restarts from the cuff's last command."""
        if self.gripper is not None and self.gripper.error() and time.monotonic() - self._gripper_reset_at > 1.0:
            # A gripper error (e.g. under voltage) makes it ignore every command, the cuff's buttons too, until a
            # reset: clear it at once, then command the opening again.
            self._gripper_reset_at = time.monotonic()
            self.node.get_logger().warn('Gripper error, resetting it')
            self.gripper.reset(block=False)
            source.restart_opening(self._gripper_target if self._gripper_target is not None else 100.0)
        if released and self._gripper_target is not None:
            source.restart_opening(self._gripper_target)
        if self.drive_gripper and self._gripper_ready and not squeezed:
            opening = source.gripper_opening()
            if opening is not None:
                self._command_gripper(opening)
        action = self._cuff.take_button()
        if action is not None and self.gripper is not None and self.gripper.calibrated() and self.gripper.ready():
            (self.gripper.close if action == 'close' else self.gripper.open)()
            self._gripper_target = 0.0 if action == 'close' else 100.0

    def _on_home_button(self, pressed):
        if pressed:
            self._home_requested = True
            if self._home_pub is not None:
                from std_msgs.msg import Empty

                self._home_pub.publish(Empty())

    def close(self):
        """Stop the raw output's stream thread, if any, shut down our executor, and destroy the node."""
        if self.raw_output is not None:
            self.raw_output.close()
        self.executor.shutdown()
        self.node.destroy_node()
