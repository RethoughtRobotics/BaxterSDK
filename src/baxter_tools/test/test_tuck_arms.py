"""Unit tests for single-arm and sequential tuck/untuck enable handling."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest  # noqa: I100

import baxter_interface  # noqa: I100
from baxter_tools import tuck_arms as tuck_mod

UNTUCK_POSITIONS = baxter_interface.settings.UNTUCK_POSITIONS
TUCK_JOINTS = {
    'left': [-1.0, -2.07, 3.0, 2.55, 0.0, 0.01, 0.0],
    'right': [1.0, -2.07, -3.0, 2.55, -0.0, 0.01, 0.0],
}


def _joint_map(limb: str, values: list[float]) -> dict[str, float]:
    names = [f'{limb}_{j}' for j in ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')]
    return dict(zip(names, values))


class _FakeLimb:
    """Minimal Limb double backed by mutable joint-angle map."""

    def __init__(self, name: str, angles: dict[str, dict[str, float]]) -> None:
        self.name = name
        self._angles = angles

    def joint_angle(self, joint: str) -> float:
        return self._angles[self.name][joint]

    def joint_angles(self) -> dict[str, float]:
        return dict(self._angles[self.name])

    def set_joint_position_speed(self, _speed: float) -> None:
        pass

    def set_joint_positions(self, cmd: dict[str, float]) -> None:
        self._angles[self.name].update(cmd)


def _make_tucker(
    monkeypatch: pytest.MonkeyPatch,
    *,
    tuck: bool,
    arm: str | None,
    initial_pose: dict[str, str],
    collide: dict[str, bool],
):
    angles = {
        limb: _joint_map(
            limb,
            TUCK_JOINTS[limb] if initial_pose[limb] == 'tuck' else UNTUCK_POSITIONS[limb],
        )
        for limb in ('left', 'right')
    }
    state = SimpleNamespace(enabled=True)
    rs = MagicMock()
    rs.state.side_effect = lambda: state

    def disable(_node: object) -> None:
        state.enabled = False

    rs.disable.side_effect = disable

    head = MagicMock()
    node = MagicMock()
    node.create_subscription.return_value = MagicMock()
    pubs = []

    def make_pub(_msg_type: object, topic: str, _qos: object) -> MagicMock:
        pub = MagicMock()
        pub.topic = topic
        pubs.append(pub)
        return pub

    node.create_publisher.side_effect = make_pub

    def fake_stream_until(_node: object, test, body=None, **_kwargs: object) -> None:
        if test():
            return
        if body is not None:
            body()
        for limb in tucker._limbs:
            target = TUCK_JOINTS[limb] if tuck else UNTUCK_POSITIONS[limb]
            angles[limb] = _joint_map(limb, list(target))
        test()

    monkeypatch.setattr(tuck_mod.baxter_interface, 'Limb', lambda n, _node: _FakeLimb(n, angles))
    monkeypatch.setattr(tuck_mod.baxter_interface, 'RobotEnable', lambda _n: rs)
    monkeypatch.setattr(tuck_mod.baxter_interface, 'Head', lambda _n: head)
    monkeypatch.setattr(tuck_mod.sync, 'stream_until', fake_stream_until)

    tucker = tuck_mod.Tuck(node, tuck, arm)
    tucker._arm_state['collide'] = dict(collide)
    return tucker, rs, pubs


def test_single_arm_tuck_keeps_robot_enabled(monkeypatch: pytest.MonkeyPatch) -> None:
    """Tucking one arm while the other is free keeps the robot enabled."""
    tucker, rs, pubs = _make_tucker(
        monkeypatch,
        tuck=True,
        arm='right',
        initial_pose={'left': 'untuck', 'right': 'untuck'},
        collide={'left': False, 'right': True},
    )
    tucker.supervised_tuck()
    tucker.clean_shutdown()

    rs.disable.assert_not_called()
    enable_pub = next(p for p in pubs if p.topic == 'robot/set_super_enable')
    assert not any(c.args[0].data is False for c in enable_pub.publish.call_args_list)


def test_sequential_second_arm_tuck_disables_robot(monkeypatch: pytest.MonkeyPatch) -> None:
    """Tucking the second arm when the first is already tucked disables the robot."""
    tucker, rs, _pubs = _make_tucker(
        monkeypatch,
        tuck=True,
        arm='left',
        initial_pose={'left': 'untuck', 'right': 'tuck'},
        collide={'left': True, 'right': True},
    )
    tucker.supervised_tuck()
    tucker.clean_shutdown()

    rs.disable.assert_called_once()


def test_single_arm_untuck_keeps_robot_enabled(monkeypatch: pytest.MonkeyPatch) -> None:
    """Untucking one arm while the other remains tucked keeps the robot enabled."""
    tucker, rs, pubs = _make_tucker(
        monkeypatch,
        tuck=False,
        arm='right',
        initial_pose={'left': 'tuck', 'right': 'tuck'},
        collide={'left': True, 'right': True},
    )
    tucker.supervised_tuck()
    tucker.clean_shutdown()

    rs.disable.assert_not_called()
    enable_pub = next(p for p in pubs if p.topic == 'robot/set_super_enable')
    assert not any(c.args[0].data is False for c in enable_pub.publish.call_args_list)
