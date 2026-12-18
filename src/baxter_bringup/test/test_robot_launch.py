"""Unit tests for baxter_bringup/launch/robot.launch.py argument and action assembly."""

import importlib.util
from pathlib import Path

import pytest
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch_ros.actions import Node

LAUNCH_PATH = Path(__file__).resolve().parents[1] / 'launch' / 'robot.launch.py'
SPEC = importlib.util.spec_from_file_location('robot_launch', LAUNCH_PATH)
assert SPEC is not None and SPEC.loader is not None
robot_launch = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(robot_launch)


def _defaults(**overrides: str) -> dict[str, str]:
    base = {
        'mode': 'vr',
        'arm': 'both',
        'camera': 'auto',
        'camera_type': 'zed',
        'wrist_cameras': 'auto',
        'torque': 'true',
        'no_gripper': 'false',
        'binary_gripper': '',
        'swap': 'false',
        'suppress_collision_avoidance': 'false',
        'session': '',
        'sim': 'true',
    }
    base.update(overrides)
    return base


def _node_args(node: Node) -> list[str]:
    return [part.text for arg in node.cmd[1:] for part in arg if hasattr(part, 'text')]


def test_vr_mode_both_arms_launches_two_teleop_nodes() -> None:
    actions = robot_launch.build_actions(_defaults(mode='vr', arm='both', sim='true'))
    nodes = [a for a in actions if isinstance(a, Node)]
    assert len(nodes) == 2
    assert not any(isinstance(a, IncludeLaunchDescription) for a in actions)


def test_hand_mode_launches_no_teleop_nodes() -> None:
    actions = robot_launch.build_actions(_defaults(mode='hand', arm='both', sim='true'))
    assert not any(isinstance(a, Node) for a in actions)


def test_policy_mode_enables_plan_and_torque() -> None:
    actions = robot_launch.build_actions(
        _defaults(mode='policy', arm='both', torque='true', no_gripper='true', sim='true')
    )
    nodes = [a for a in actions if isinstance(a, Node)]
    assert len(nodes) == 2
    for node, arm in zip(nodes, ('left', 'right')):
        args = _node_args(node)
        assert '--input' in args and 'plan' in args
        assert '--torque' in args
        assert '--no-gripper' in args
        assert f'/policy/{arm}/trigger' in args


def test_session_launches_recorder_process(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv('RAI_DIR', str(tmp_path))
    actions = robot_launch.build_actions(_defaults(mode='hand', arm='left', session='Plug_In_Lamp', sim='true'))
    procs = [a for a in actions if isinstance(a, ExecuteProcess)]
    assert len(procs) == 1


def test_defaults_yaml_loads_and_cli_overrides_custom_yaml(tmp_path: Path) -> None:
    defaults = robot_launch.load_defaults()
    assert defaults['mode'] == 'vr'
    assert defaults['arm'] == 'both'
    assert defaults['torque'] == 'true'
    assert defaults['vr_linear_speed'] == '0.3'

    custom_robot = tmp_path / 'custom_robot.yaml'
    custom_robot.write_text('mode: policy\narm: left\nsim: true\ncamera: false\nwrist_cameras: false\n')
    custom_vr = tmp_path / 'custom_vr.yaml'
    custom_vr.write_text('torque: true\nno_gripper: true\n')
    actions = robot_launch.build_actions({'arm': 'right'}, config_path=custom_robot, vr_config_path=custom_vr)
    nodes = [a for a in actions if isinstance(a, Node)]
    assert len(nodes) == 1
    args = _node_args(nodes[0])
    assert '--arm' in args and 'right' in args
    assert '--input' in args and 'plan' in args
    assert '--torque' in args
    assert '--no-gripper' in args


@pytest.mark.parametrize(
    'overrides',
    [
        {'mode': 'invalid'},
        {'arm': 'middle'},
        {'mode': 'policy', 'swap': 'true'},
        {'camera_type': 'webcam'},
        {'session': 'Bad__Name'},
    ],
)
def test_invalid_arguments_raise_value_error(overrides: dict[str, str]) -> None:
    with pytest.raises(ValueError):
        robot_launch.build_actions(_defaults(**overrides))
