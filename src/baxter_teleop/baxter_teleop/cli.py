"""Command line of the teleop node: `python -m baxter_teleop [options]` (scripts/run_teleop.sh runs it)."""

import argparse
import os
import subprocess
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory

from .inputs.plan import PlanTarget
from .inputs.trajectory import TrajectoryTarget
from .inputs.vr import Nudge, Takeover, VRTarget
from .settings import DEFAULTS, servo_feedback_for
from .teleop import Teleop


def config_file(name):
    """A path as given, else a file in the installed config/."""
    if os.path.exists(name):
        return name
    return os.path.join(get_package_share_directory('baxter_teleop'), 'config', name)


def parser():
    p = argparse.ArgumentParser(prog='python -m baxter_teleop', description='Baxter arm teleop')
    p.add_argument('--arm', choices=['left', 'right'], default='right', help='arm to control (default: right)')
    p.add_argument(
        '--input',
        choices=['keyboard', 'vr', 'trajectory', 'plan'],
        default='keyboard',
        help="command source; 'trajectory': timed TCP paths (--trajectory-topic) with the VR trigger and B button; "
        "'plan': a policy's timed TCP plan (--trajectory-topic) played as replay plays a demo (output replay)",
    )
    p.add_argument(
        '--trajectory-topic', default=None, help='timed TCP path topic, nav_msgs/Path (default: /policy/{arm}/path)'
    )
    p.add_argument(
        '--feedforward',
        choices=['on', 'off'],
        default='on',
        help="trajectory input: add the path's own velocity to the servo (default: on)",
    )
    p.add_argument(
        '--interpolation',
        choices=['linear', 'cubic', 'smooth'],
        default='linear',
        help="trajectory input: 'smooth' takes the pose and its velocity from a smoothing spline fit (default: linear)",
    )
    p.add_argument(
        '--trajectory-end',
        choices=['hold', 'continue'],
        default='hold',
        help="trajectory input past its last pose: hold it, or continue the last segment's velocity (default: hold)",
    )
    p.add_argument(
        '--trajectory-shift', type=float, default=0.0, help='trajectory input: evaluate the path this many s later'
    )
    p.add_argument(
        '--vr-topic', default=None, help='VR target topic (default: /vive/{arm}/target from libsurvive_ros2)'
    )
    p.add_argument(
        '--swap-hands',
        choices=['true', 'false'],
        default=None,
        help="override the VR config's swap_hands (true: facing Baxter, each arm driven by the other hand's "
        "controller; false: on Baxter's side, x and y of the axis maps negated)",
    )
    p.add_argument(
        '--vr-config',
        default=DEFAULTS['vr_config'],
        help='VR mapping YAML, a path or a file in the installed config/ (default: %(default)s)',
    )
    p.add_argument(
        '--vr-gain', type=float, default=DEFAULTS['vr_gain'], help='VR pose servo gain in 1/s (default: %(default)s)'
    )
    p.add_argument(
        '--vr-trigger-topic', default=None, help='VR trigger topic for the gripper (default: /vive/{arm}/trigger)'
    )
    p.add_argument(
        '--vr-b-button-topic',
        nargs='+',
        default=None,
        help='VR B button topic(s), a press on any sends the arm home (default: /vive/{arm}/b_button)',
    )
    p.add_argument(
        '--steer',
        action='store_true',
        help="a policy's plan or target stream: a held cuff steers it, position control kept, instead of zero-g",
    )
    p.add_argument(
        '--stiffness',
        action='store_true',
        help="steer (as --steer) by stiffness: a held cuff softens the arm on the plan by the node's stiffness slider (inputs/stiffness.py)",
    )
    p.add_argument(
        '--torque',
        action='store_true',
        help='send setpoints to the robot-side torque loop (torque_executor.py in the baxter-zenoh bridge container), never to Baxter',
    )
    p.add_argument(
        '--takeover',
        nargs='?',
        const='replace',
        choices=('replace', 'nudge'),
        help="VR input following a policy's --vr-topic: while your controller's trackpad is touched, "
        "'replace' (the default): your controller (/vive/{hand}/target, its trigger the gripper) drives "
        "instead, and the policy continues from where you leave the arm; 'nudge': the policy keeps "
        'driving and your hand motion since the touch is added to its goal, fading out after you lift '
        '(inputs.vr.Nudge). Engage the policy with its start script: the touch is no deadman here',
    )
    p.add_argument(
        '--nudge-rotation',
        type=float,
        default=1.0,
        help='--takeover nudge: scale of your wrist turn in the offset, 0 for position only (default: %(default)s)',
    )
    p.add_argument(
        '--takeover-config',
        default=DEFAULTS['vr_config'],
        help="--takeover: your controller's VR mapping, as when demonstrating (default: %(default)s)",
    )
    p.add_argument(
        '--no-gripper',
        action='store_true',
        help='leave the gripper to the cuff buttons: the VR trigger does not drive it and going home (B, '
        'H, the home button) does not open it',
    )
    p.add_argument(
        '--binary-gripper',
        type=float,
        nargs='?',
        const=0.5,
        metavar='B',
        default=None,
        help="the trigger (a VR controller's, or a policy's gripper plan; 0 open, 1 closed) only opens or closes "
        'the gripper fully: at or below B it opens, at or above 1 - B it closes, between it keeps its last state '
        '(B: 0.5 if not given, one line at half way)',
    )
    p.add_argument(
        '--home-button',
        default='right_button_ok',
        help="robot button (DigitalIO component) that sends the arm home, as B; every arm's teleop listens, "
        "so one press homes both (default: the right navigator's OK; '' for none)",
    )
    p.add_argument(
        '--output',
        choices=['velocity', 'raw', 'raw_id'],
        default=DEFAULTS['output'],
        help="joint command (default: %(default)s): VELOCITY_MODE, 'raw' a jerk-limited setpoint streamed at 200 Hz in "
        "RAW_POSITION_MODE, 'raw_id' raw plus inverse dynamics feedforward (raw modes bypass collision avoidance)",
    )
    p.add_argument(
        '--ik',
        choices=['dls', 'bounded'],
        default='bounded',
        help="IK: 'bounded' (default) least squares with joint limits as hard bounds, so a joint at its "
        "limit no longer stops the hand; 'dls' scales the whole motion to a stop at a limit",
    )
    p.add_argument(
        '--servo-feedback',
        choices=['measured', 'setpoint'],
        default=None,
        help='what the pose servo closes on: the measured arm or, with a raw output, its own setpoint, so '
        'the Cartesian loop cannot hunt on joint friction; default: '
        f'{DEFAULTS["servo_feedback"]} with a raw output, measured with velocity',
    )
    p.add_argument(
        '--joint-accel-scale',
        type=float,
        default=DEFAULTS['joint_accel_scale'],
        help='scale the joint acceleration limits (4 rad/s^2 shoulder/elbow, 6 wrist; default: %(default)s); '
        'raw outputs overshoot reversals when the servo asks for more than the limit allows',
    )
    p.add_argument(
        '--posture-gain',
        type=float,
        default=DEFAULTS['posture_gain'],
        help='pull the elbow toward untuck in the null space of the hand task, in 1/s (0 = off; default: '
        '%(default)s); 0.5 avoids excess damping along curved paths',
    )
    p.add_argument(
        '--null',
        dest='posture_gain',
        action='store_const',
        const=1.4,
        default=argparse.SUPPRESS,
        help='the null-space untuck pull at 1.4/s; with --posture-gain, the last option wins',
    )
    p.add_argument(
        '--frame', choices=['tool', 'base'], default='base', help='frame keys are expressed in (default: base)'
    )
    p.add_argument(
        '--tcp-offset',
        type=float,
        default=None,
        help="TCP as [0, 0, Z] in the wrist frame, metres (default: teleop.yaml's tcp.offset)",
    )
    p.add_argument(
        '--linear-speed',
        type=float,
        default=None,
        help=f'key speed / VR cap in m/s (default: keys 0.20, VR {DEFAULTS["vr_linear_speed"]})',
    )
    p.add_argument(
        '--angular-speed',
        type=float,
        default=None,
        help=f'key speed / VR cap in rad/s (default: keys 0.8, VR {DEFAULTS["vr_angular_speed"]})',
    )
    p.add_argument('--key-hold-initial', type=float, default=0.55, help='seconds a first keypress stays active')
    p.add_argument('--max-linear-velocity', type=float, default=1.40, help='max linear velocity in m/s')
    p.add_argument('--max-angular-velocity', type=float, default=14.00, help='max angular velocity in rad/s')
    p.add_argument('--max-linear-delta', type=float, default=0.020, help='max linear delta per cycle in meters')
    p.add_argument('--max-angular-delta', type=float, default=0.200, help='max angular delta per cycle in radians')
    p.add_argument('--max-delta-jump', type=float, default=0.300, help='max Euclidean jump between consecutive deltas')
    p.add_argument('--gripper-step', type=float, default=2.0, help='gripper position delta per keypress in percent')
    return p


def main(argv=None):
    p = parser()
    args, ros_args = p.parse_known_args(sys.argv[1:] if argv is None else argv)
    if args.binary_gripper is not None and not 0 < args.binary_gripper <= 0.5:
        p.error('--binary-gripper B: above 0 and at most 0.5 (B and 1 - B must not cross)')
    if args.takeover and (args.input != 'vr' or args.vr_topic is None):
        p.error("--takeover needs --input vr following a policy's target (--vr-topic)")
    args.steer = args.steer or args.stiffness
    if args.steer and not (args.input == 'plan' or (args.input == 'vr' and args.vr_topic is not None)):
        p.error(
            "--steer steers a policy: use it with --input plan or --input vr following a policy's target (--vr-topic)"
        )
    if args.steer and args.input == 'vr' and args.output == 'velocity':
        p.error('--steer adds to a streamed setpoint: use it with --output raw or raw_id')
    if args.torque and (args.steer or (args.output not in ('raw', 'raw_id') and args.input != 'plan')):
        p.error('--torque replaces --steer and needs --output raw or raw_id, or --input plan (torque while held)')
    if args.input == 'plan':  # a plan is played by the replay stream, never through the servo and IK
        args.output = 'replay'
    args.servo_feedback = servo_feedback_for(args.output, args.servo_feedback)
    if args.input in ('vr', 'trajectory', 'plan'):
        args.vr_config = config_file(args.vr_config)
        args.takeover_config = config_file(args.takeover_config)
        vr_linear, vr_angular = Teleop.VR_SPEEDS
        args.linear_speed = vr_linear if args.linear_speed is None else args.linear_speed
        args.angular_speed = vr_angular if args.angular_speed is None else args.angular_speed

    rclpy.init(args=[sys.argv[0], *ros_args])
    teleop = Teleop(
        arm=args.arm,
        torque=args.torque,
        output=args.output,
        ik=args.ik,
        posture_gain=args.posture_gain,
        joint_accel_scale=args.joint_accel_scale,
        servo_feedback=args.servo_feedback,
        frame=args.frame,
        tcp_offset=args.tcp_offset,
        linear_speed=args.linear_speed,
        angular_speed=args.angular_speed,
        key_hold_initial=args.key_hold_initial,
        max_linear_velocity=args.max_linear_velocity,
        max_angular_velocity=args.max_angular_velocity,
        max_linear_delta=args.max_linear_delta,
        max_angular_delta=args.max_angular_delta,
        max_delta_jump=args.max_delta_jump,
        gripper_step=args.gripper_step,
    )
    teleop.drive_gripper = not args.no_gripper
    teleop.binary_gripper = args.binary_gripper
    config = {'args': vars(args), 'tcp_offset': teleop.tcp_offset.tolist(), 'ik': type(teleop.ik).__name__}
    # The controller (libsurvive_ros2 /vive/{hand}/...) driving this arm; swap_hands crosses them.
    hand = args.arm
    swap_hands = None if args.swap_hands is None else args.swap_hands == 'true'
    if args.input in ('vr', 'trajectory', 'plan'):
        with open(args.vr_config) as f:
            config['vr_config'] = f.read()
        config['swap_hands'] = (
            yaml.safe_load(config['vr_config']).get('swap_hands', False) if swap_hands is None else swap_hands
        )
        if config['swap_hands']:
            hand = {'left': 'right', 'right': 'left'}[args.arm]
    source = os.path.dirname(os.path.realpath(__file__))
    config['git'] = subprocess.run(
        ['git', '-C', source, 'describe', '--always', '--dirty'], capture_output=True, text=True
    ).stdout.strip()
    teleop.telemetry.config(config)
    try:
        if args.input == 'vr':
            target = VRTarget(
                teleop.node,
                args.vr_topic or f'/vive/{hand}/target',
                args.vr_config,
                args.vr_gain,
                teleop.linear_speed,
                teleop.angular_speed,
                swap_hands=swap_hands,
            )
            if args.takeover:
                own = VRTarget(
                    teleop.node,
                    f'/vive/{hand}/target',
                    args.takeover_config,
                    args.vr_gain,
                    teleop.linear_speed,
                    teleop.angular_speed,
                    swap_hands=swap_hands,
                )
                if args.takeover == 'nudge':
                    target = Nudge(target, own, rotation=args.nudge_rotation)
                    teleop.node.get_logger().info(
                        f'Nudge: touch the {hand} controller trackpad and move to offset the policy, lift to fade out'
                    )
                else:
                    target = Takeover(target, own)
                    teleop.node.get_logger().info(
                        f'Takeover: touch the {hand} controller trackpad to drive, lift to hand back to the policy'
                    )
            teleop.spin_vr(
                trigger_topic=args.vr_trigger_topic or f'/vive/{hand}/trigger',
                b_button_topic=args.vr_b_button_topic or f'/vive/{hand}/b_button',
                home_button=args.home_button,
                target=target,
                takeover_trigger_topic=f'/vive/{hand}/trigger' if args.takeover else None,
                steer=args.steer,
                stiffness=args.stiffness,
            )
        elif args.input == 'plan':
            teleop.spin_vr(
                trigger_topic=args.vr_trigger_topic or f'/policy/{args.arm}/trigger',
                b_button_topic=args.vr_b_button_topic or f'/vive/{hand}/b_button',
                home_button=args.home_button,
                target=PlanTarget(teleop.node, args.trajectory_topic or f'/policy/{args.arm}/path', teleop.kinematics),
                steer=args.steer,
                stiffness=args.stiffness,
            )
        elif args.input == 'trajectory':
            # The VR policy servo's gain and per-axis scales, so a path is chased as a VR target is
            vr = yaml.safe_load(config['vr_config'])
            teleop.spin_vr(
                trigger_topic=args.vr_trigger_topic or f'/policy/{args.arm}/trigger',
                b_button_topic=args.vr_b_button_topic or f'/vive/{hand}/b_button',
                home_button=args.home_button,
                target=TrajectoryTarget(
                    teleop.node,
                    args.trajectory_topic or f'/policy/{args.arm}/path',
                    args.vr_gain,
                    teleop.linear_speed,
                    teleop.angular_speed,
                    scale=vr['linear_scale'] + vr['angular_scale'],
                    feedforward=args.feedforward == 'on',
                    interpolation=args.interpolation,
                    end=args.trajectory_end,
                    shift=args.trajectory_shift,
                ),
            )
        else:
            teleop.spin()
    finally:
        teleop.close()
        rclpy.shutdown()
