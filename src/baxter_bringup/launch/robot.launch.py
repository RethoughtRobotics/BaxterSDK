"""Bringup launch file for Baxter VR teleop, kinesthetic teaching, and policy execution.

Examples:
    ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=both
    ros2 launch baxter_bringup robot.launch.py mode:=hand session:=Plug_In_Lamp
    ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both torque:=true
"""

import glob
import os
import re
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parse_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _venv_site_packages() -> str | None:
    """Return .venv-ros site-packages path when present in the workspace."""
    candidates = []
    if 'BAXTER_WS' in os.environ:
        candidates.append(Path(os.environ['BAXTER_WS']))
    try:
        share = Path(get_package_share_directory('baxter_bringup')).resolve()
        candidates.extend(share.parents)
    except Exception:
        pass
    for base in candidates:
        matches = sorted(glob.glob(str(base / '.venv-ros' / 'lib' / 'python*' / 'site-packages')))
        if matches:
            return matches[0]
    return None


def _teleop_env() -> dict[str, str]:
    site_pkgs = _venv_site_packages()
    if not site_pkgs:
        return {}
    existing = os.environ.get('PYTHONPATH', '')
    merged = f'{site_pkgs}:{existing}' if existing else site_pkgs
    return {'PYTHONPATH': merged}


def _resolve_rethought_ai_dir() -> Path | None:
    if 'RAI_DIR' in os.environ:
        path = Path(os.environ['RAI_DIR'])
        return path if path.is_dir() else None
    try:
        share = Path(get_package_share_directory('baxter_bringup')).resolve()
        for parent in share.parents:
            candidate = parent / 'rethought_ai'
            if candidate.is_dir():
                return candidate
    except Exception:
        pass
    return None


def build_actions(params: dict[str, str]) -> list:
    """Build ROS 2 launch actions from resolved string launch arguments."""
    mode = params['mode'].strip().lower()
    if mode not in ('vr', 'hand', 'policy'):
        raise ValueError(f"mode must be 'vr', 'hand', or 'policy', got '{mode}'")

    arm_arg = params['arm'].strip().lower()
    if arm_arg not in ('left', 'right', 'both'):
        raise ValueError(f"arm must be 'left', 'right', or 'both', got '{arm_arg}'")
    arms = ('left', 'right') if arm_arg == 'both' else (arm_arg,)

    sim = _parse_bool(params['sim'])
    swap = _parse_bool(params['swap'])
    torque = _parse_bool(params['torque'])
    no_gripper = _parse_bool(params['no_gripper'])
    binary_gripper = params['binary_gripper'].strip()
    suppress_ca = _parse_bool(params['suppress_collision_avoidance'])
    session = params['session'].strip()
    camera_type = params['camera_type'].strip().lower()
    if camera_type not in ('zed', 'realsense'):
        raise ValueError(f"camera_type must be 'zed' or 'realsense', got '{camera_type}'")

    if mode == 'policy' and swap:
        raise ValueError('swap:=true is incompatible with mode:=policy')

    if session:
        if not re.match(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$', session):
            raise ValueError(f"Invalid session name '{session}'")
        if session.endswith('_') or '__' in session:
            raise ValueError(f"Session name '{session}' must not end with '_' or contain '__'")

    camera_arg = params['camera'].strip().lower()
    if camera_arg == 'auto':
        use_camera = (mode == 'policy' or bool(session)) and not sim
    else:
        use_camera = _parse_bool(camera_arg)

    wrist_arg = params['wrist_cameras'].strip().lower()
    use_wrist_cameras = (not sim) if wrist_arg == 'auto' else _parse_bool(wrist_arg)

    actions = []
    iface_share = get_package_share_directory('baxter_interface')

    if use_wrist_cameras:
        actions.append(
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(os.path.join(iface_share, 'launch', 'cameras.launch.xml'))
            )
        )

    if use_camera:
        if camera_type == 'zed':
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(iface_share, 'launch', 'third_eye_zed.launch.py'))
                )
            )
        else:
            rs_share = get_package_share_directory('realsense2_camera')
            third_eye_yaml = os.path.join(iface_share, 'config', 'third_eye.yaml')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(rs_share, 'launch', 'rs_launch.py')),
                    launch_arguments={
                        'camera_namespace': 'cameras',
                        'camera_name': 'third_eye',
                        'config_file': third_eye_yaml,
                    }.items(),
                )
            )

    if mode in ('vr', 'policy'):
        env = _teleop_env()
        for arm in arms:
            node_args = ['--arm', arm]
            if mode == 'vr':
                node_args.extend(['--input', 'vr'])
                if swap:
                    node_args.extend(['--swap-hands', 'false'])
            else:
                node_args.extend([
                    '--input',
                    'plan',
                    '--vr-config',
                    'vr_axes_policy.yaml',
                    '--vr-trigger-topic',
                    f'/policy/{arm}/trigger',
                ])
                if torque:
                    node_args.append('--torque')
            if len(arms) == 2:
                node_args.extend(['--vr-b-button-topic', '/vive/left/b_button', '/vive/right/b_button'])
            if no_gripper:
                node_args.append('--no-gripper')
            if binary_gripper:
                node_args.extend(['--binary-gripper', binary_gripper])
            if suppress_ca:
                node_args.append('--suppress-collision-avoidance')

            actions.append(
                Node(
                    package='baxter_teleop',
                    executable='baxter_teleop',
                    name=f'{arm}_arm_ee_teleop',
                    arguments=node_args,
                    additional_env=env,
                    output='screen',
                    emulate_tty=True,
                )
            )

    if session:
        rai_dir = _resolve_rethought_ai_dir()
        if rai_dir is None:
            raise ValueError('session recording requested but rethought_ai directory was not found (set RAI_DIR)')
        record_bin = rai_dir / '.venv' / 'bin' / 'record'
        cmd = [str(record_bin), 'record', 'baxter.yaml', '--session', session, '--no-viz']
        if len(arms) == 1:
            other = 'right' if arms[0] == 'left' else 'left'
            cmd.extend(['--exclude', other])
        actions.append(
            ExecuteProcess(
                cmd=cmd,
                cwd=str(rai_dir),
                output='screen',
            )
        )

    return actions


def _launch_setup(context, *args, **kwargs):
    keys = (
        'mode',
        'arm',
        'camera',
        'camera_type',
        'wrist_cameras',
        'torque',
        'no_gripper',
        'binary_gripper',
        'swap',
        'suppress_collision_avoidance',
        'session',
        'sim',
    )
    params = {k: LaunchConfiguration(k).perform(context) for k in keys}
    return build_actions(params)


def generate_launch_description():
    """Generate the Baxter bringup launch description."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'mode',
            default_value='vr',
            description='Operating mode: vr (VR teleop), hand (kinesthetic cuff teaching), or policy (plan executor)',
        ),
        DeclareLaunchArgument('arm', default_value='both', description='Arms to control: left, right, or both'),
        DeclareLaunchArgument(
            'camera',
            default_value='auto',
            description='Launch third_eye camera: auto (on for policy/session), true, or false',
        ),
        DeclareLaunchArgument(
            'camera_type', default_value='zed', description='Third-eye camera type: zed or realsense'
        ),
        DeclareLaunchArgument(
            'wrist_cameras',
            default_value='auto',
            description='Launch wrist camera processing node: auto (on unless sim:=true), true, or false',
        ),
        DeclareLaunchArgument(
            'torque',
            default_value='true',
            description='With mode:=policy, use torque mode while cuff is held (true or false)',
        ),
        DeclareLaunchArgument('no_gripper', default_value='false', description='Leave gripper control to cuff buttons'),
        DeclareLaunchArgument(
            'binary_gripper',
            default_value='',
            description='Optional binary gripper threshold B in (0, 0.5] (empty keeps analog)',
        ),
        DeclareLaunchArgument(
            'swap',
            default_value='false',
            description='With mode:=vr, stand beside Baxter instead of facing it',
        ),
        DeclareLaunchArgument(
            'suppress_collision_avoidance',
            default_value='false',
            description='Suppress Baxter onboard collision avoidance on active arms while teleop runs',
        ),
        DeclareLaunchArgument(
            'session',
            default_value='',
            description='Optional RethoughtAI recording session name (letters, digits, _, ., -)',
        ),
        DeclareLaunchArgument('sim', default_value='false', description='Simulation mode (skips hardware cameras)'),
        OpaqueFunction(function=_launch_setup),
    ])
