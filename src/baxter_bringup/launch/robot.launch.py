"""Bringup launch file for Baxter VR teleop, kinesthetic teaching, and policy execution.

Examples:
    ros2 launch baxter_bringup robot.launch.py
    ros2 launch baxter_bringup robot.launch.py vr:=true arm:=both
    ros2 launch baxter_bringup robot.launch.py session:=Plug_In_Lamp torque:=true
"""

import glob
import os
import re
import subprocess
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_config_path() -> Path:
    source = Path(__file__).resolve().parents[1] / 'config' / 'robot.yaml'
    if source.is_file():
        return source
    return Path(get_package_share_directory('baxter_bringup')) / 'config' / 'robot.yaml'


def _default_vr_config_path() -> Path:
    source = Path(__file__).resolve().parents[2] / 'baxter_teleop' / 'config' / 'vr.yaml'
    if source.is_file():
        return source
    return Path(get_package_share_directory('baxter_teleop')) / 'config' / 'vr.yaml'


def _stringify(value: object) -> str:
    if value is None:
        return ''
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def _read_yaml_mapping(path: Path) -> dict[str, str]:
    with open(path) as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f'Expected mapping in {path}, got {type(data).__name__}')
    return {str(k): _stringify(v) for k, v in data.items()}


def load_defaults(
    config_path: str | Path | None = None,
    vr_config_path: str | Path | None = None,
) -> dict[str, str]:
    """Load bringup defaults (robot.yaml) and VR/teleop defaults (vr.yaml), with optional overlays."""
    defaults = _read_yaml_mapping(_default_config_path())
    defaults.update(_read_yaml_mapping(_default_vr_config_path()))
    if config_path:
        override = Path(config_path)
        if override.resolve() != _default_config_path().resolve():
            defaults.update(_read_yaml_mapping(override))
    if vr_config_path:
        vr_override = Path(vr_config_path)
        if vr_override.resolve() != _default_vr_config_path().resolve():
            defaults.update(_read_yaml_mapping(vr_override))
    return defaults


def _parse_bool(value: str) -> bool:
    v = value.strip().lower()
    if v in ('1', 'true', 'yes', 'on'):
        return True
    if v in ('0', 'false', 'no', 'off'):
        return False
    raise ValueError(f"Expected boolean ('true' or 'false'), got '{value}'")


def _process_running(*patterns: str) -> bool:
    """Return True if any running process command line contains one of `patterns`."""
    try:
        out = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True, check=False).stdout
    except OSError:
        return False
    return any(p in line for line in out.splitlines() for p in patterns)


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


def build_actions(
    params: dict[str, str],
    config_path: str | Path | None = None,
    vr_config_path: str | Path | None = None,
) -> list:
    """Build ROS 2 launch actions from robot.yaml + vr.yaml defaults overlaid with launch arguments."""
    resolved = load_defaults(config_path, vr_config_path)
    for key, value in params.items():
        if value != '':
            resolved[key] = value

    vr = _parse_bool(resolved['vr'])

    arm_arg = resolved['arm'].strip().lower()
    if arm_arg not in ('left', 'right', 'both'):
        raise ValueError(f"arm must be 'left', 'right', or 'both', got '{arm_arg}'")
    arms = ('left', 'right') if arm_arg == 'both' else (arm_arg,)

    sim = _parse_bool(resolved['sim'])
    swap = _parse_bool(resolved['swap'])
    torque = _parse_bool(resolved['torque'])
    no_gripper = _parse_bool(resolved['no_gripper'])
    binary_gripper = resolved['binary_gripper'].strip()
    if binary_gripper.lower() == 'none':
        binary_gripper = ''
    suppress_ca = _parse_bool(resolved['suppress_collision_avoidance'])
    session = resolved['session'].strip()
    camera_type = resolved['camera_type'].strip().lower()
    if camera_type not in ('zed', 'realsense'):
        raise ValueError(f"camera_type must be 'zed' or 'realsense', got '{camera_type}'")

    if not vr and swap:
        raise ValueError('swap:=true requires vr:=true')

    if session:
        if not re.match(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$', session):
            raise ValueError(f"Invalid session name '{session}'")
        if session.endswith('_') or '__' in session:
            raise ValueError(f"Session name '{session}' must not end with '_' or contain '__'")

    camera_arg = resolved['camera'].strip().lower()
    if camera_arg == 'auto':
        use_camera = (not vr or bool(session)) and not sim
    else:
        use_camera = _parse_bool(camera_arg)

    wrist_arg = resolved['wrist_cameras'].strip().lower()
    use_wrist_cameras = (not sim) if wrist_arg == 'auto' else _parse_bool(wrist_arg)

    actions = []
    iface_share = get_package_share_directory('baxter_interface')

    if use_wrist_cameras:
        if wrist_arg == 'auto' and _process_running('baxter_interface/lib/baxter_interface/cameras'):
            actions.append(LogInfo(msg='Wrist camera node already running; skipping duplicate launch.'))
        else:
            actions.append(
                IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(os.path.join(iface_share, 'launch', 'cameras.launch.xml'))
                )
            )

    if use_camera:
        if camera_arg == 'auto' and _process_running('third_eye_zed', 'zed_container', 'realsense2_camera'):
            actions.append(LogInfo(msg='Third-eye camera node already running; skipping duplicate launch.'))
        elif camera_type == 'zed':
            try:
                get_package_share_directory('zed_wrapper')
            except PackageNotFoundError as exc:
                msg = (
                    'zed_wrapper is not installed in this workspace. '
                    'Install with: sudo apt install python3-vcstool && vcs import src < baxter.repos && '
                    'colcon build --base-paths src --symlink-install '
                    '(or pass camera_type:=realsense / camera:=false).'
                )
                if camera_arg != 'auto':
                    raise RuntimeError(msg) from exc
                actions.append(LogInfo(msg=f'{msg} Continuing without third-eye camera.'))
            else:
                actions.append(
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(iface_share, 'launch', 'third_eye_zed.launch.py'))
                    )
                )
        else:
            try:
                rs_share = get_package_share_directory('realsense2_camera')
            except PackageNotFoundError as exc:
                msg = (
                    'realsense2_camera is not installed. '
                    'Run: sudo apt install ros-${ROS_DISTRO}-realsense2-camera '
                    '(or pass camera_type:=zed / camera:=false).'
                )
                if camera_arg != 'auto':
                    raise RuntimeError(msg) from exc
                actions.append(LogInfo(msg=f'{msg} Continuing without third-eye camera.'))
            else:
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

    env = _teleop_env()
    for arm in arms:
        node_args = ['--arm', arm]
        if vr:
            node_args.extend([
                '--input',
                'vr',
                '--vr-gain',
                resolved['vr_gain'],
                '--linear-speed',
                resolved['vr_linear_speed'],
                '--angular-speed',
                resolved['vr_angular_speed'],
                '--vr-config',
                resolved['vr_config'],
            ])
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
        'vr',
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
    config_path = LaunchConfiguration('config').perform(context).strip() or None
    vr_config_path = LaunchConfiguration('vr_config').perform(context).strip() or None
    params = {k: LaunchConfiguration(k).perform(context) for k in keys}
    return build_actions(params, config_path=config_path, vr_config_path=vr_config_path)


def generate_launch_description():
    """Generate the Baxter bringup launch description."""
    default_cfg = str(_default_config_path())
    default_vr_cfg = str(_default_vr_config_path())
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=default_cfg,
            description='Path to bringup stack YAML file (default: baxter_bringup/config/robot.yaml)',
        ),
        DeclareLaunchArgument(
            'vr_config',
            default_value=default_vr_cfg,
            description='Path to VR and teleop behavior YAML file (default: baxter_teleop/config/vr.yaml)',
        ),
        DeclareLaunchArgument(
            'vr',
            default_value='',
            description='Enable VR controller teleoperation (default: false, uses plan + cuff torque)',
        ),
        DeclareLaunchArgument(
            'arm',
            default_value='',
            description='Arms to control: left, right, or both (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'camera',
            default_value='',
            description='Third-eye camera: auto, true, or false (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'camera_type',
            default_value='',
            description='Third-eye camera type: zed or realsense (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'wrist_cameras',
            default_value='',
            description='Wrist camera processing node: auto, true, or false (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'torque',
            default_value='',
            description='Use torque mode while cuff is held (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'no_gripper',
            default_value='',
            description='Leave gripper control to cuff buttons (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'binary_gripper',
            default_value='',
            description='Optional binary gripper threshold B in (0, 0.5] or none (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'swap',
            default_value='',
            description='With vr:=true, stand beside Baxter instead of facing it (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'suppress_collision_avoidance',
            default_value='',
            description='Suppress Baxter onboard collision avoidance on active arms (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'session',
            default_value='',
            description='Optional RethoughtAI recording session name (empty uses config YAML)',
        ),
        DeclareLaunchArgument(
            'sim',
            default_value='',
            description='Simulation mode (empty uses config YAML)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
