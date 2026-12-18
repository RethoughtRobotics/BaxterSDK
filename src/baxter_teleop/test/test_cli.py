"""The command line: policy chains (--input plan, --torque, --takeover) and invalid combinations."""

import os
import types

import numpy as np
import pytest

from baxter_teleop import cli

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


class FakeTeleop:
    VR_SPEEDS = (0.5, 1.0)
    init_kwargs = None
    spun = None

    def __init__(self, **kwargs):
        FakeTeleop.init_kwargs = kwargs
        self.node = types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(info=print))
        self.tcp_offset = np.zeros(3)
        self.ik = self.kinematics = None
        self.telemetry = types.SimpleNamespace(config=lambda config: None)
        self.linear_speed, self.angular_speed = kwargs['linear_speed'], kwargs['angular_speed']

    def spin_vr(self, **kwargs):
        FakeTeleop.spun = kwargs

    def close(self):
        pass


@pytest.fixture
def run(monkeypatch):
    monkeypatch.setattr(cli, 'Teleop', FakeTeleop)
    monkeypatch.setattr(cli, 'VRTarget', lambda *args, **kwargs: object())
    monkeypatch.setattr(cli, 'PlanTarget', lambda *args, **kwargs: object())
    monkeypatch.setattr(cli, 'config_file', lambda name: os.path.join(CONFIG, os.path.basename(name)))
    monkeypatch.setattr(cli.rclpy, 'init', lambda args: None)
    monkeypatch.setattr(cli.rclpy, 'shutdown', lambda: None)

    def main(*argv):
        FakeTeleop.init_kwargs = None
        FakeTeleop.spun = None
        cli.main(['--arm', 'left', '--vr-config', 'vr_axes_policy.yaml', *argv])
        return FakeTeleop.init_kwargs, FakeTeleop.spun

    return main


TARGET = ('--input', 'vr', '--vr-topic', '/policy/left/target')


@pytest.mark.parametrize('chain', [TARGET, ('--input', 'plan')])
def test_torque_reaches_both_policy_chains(run, chain):
    init_kw, spun = run(*chain, '--torque')
    assert init_kw['torque'] is True
    assert spun is not None


@pytest.mark.parametrize(
    'argv',
    [
        ('--input', 'vr', '--takeover'),  # no policy --vr-topic
        ('--input', 'plan', '--takeover'),
        (*TARGET, '--output', 'velocity', '--torque'),
    ],
)
def test_invalid_policy_flag_combinations_are_refused(run, argv):
    with pytest.raises(SystemExit):
        run(*argv)
