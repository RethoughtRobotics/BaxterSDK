import numpy as np

from baxter_interface.speed_gate import FIRST, JC_VELOCITY, SpeedGate

NAMES = [f'left_{j}' for j in ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')]
LIMIT = np.array([JC_VELOCITY[n.split('_')[1]] for n in NAMES])


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def gate_at(q):
    clock = Clock()
    gate = SpeedGate(clock)
    gate.measured = lambda: dict(zip(NAMES, q))
    return gate, clock


def test_a_far_command_moves_at_most_the_limit_each_period():
    gate, clock = gate_at(np.zeros(7))
    sent, _ = gate.positions(NAMES, np.ones(7))
    assert np.allclose(sent, LIMIT * FIRST)
    for _ in range(50):
        clock.t += 0.005
        before = sent
        sent, clipped = gate.positions(NAMES, np.ones(7))
        assert np.all(np.abs(sent - before) <= LIMIT * 0.005 + 1e-12)


def test_a_slow_command_passes_unchanged():
    gate, clock = gate_at(np.zeros(7))
    gate.positions(NAMES, np.zeros(7))
    clock.t += 0.005
    target = LIMIT * 0.005 * 0.5
    sent, clipped = gate.positions(NAMES, target)
    assert np.allclose(sent, target) and not clipped


def test_after_a_pause_it_starts_from_the_measured_arm_not_the_last_command():
    gate, clock = gate_at(np.zeros(7))
    gate.positions(NAMES, np.full(7, 0.001))
    gate.measured = lambda: dict(zip(NAMES, np.full(7, 0.5)))
    clock.t += 1.0
    sent, _ = gate.positions(NAMES, np.full(7, 0.5))
    assert np.allclose(sent, 0.5)


def test_velocities_are_clipped_to_the_limit():
    gate, _ = gate_at(np.zeros(7))
    assert np.allclose(gate.velocities(NAMES, np.full(7, 10.0)), LIMIT)


def test_one_gate_per_arm_is_shared():
    assert SpeedGate.of('left') is SpeedGate.of('left') and SpeedGate.of('left') is not SpeedGate.of('right')
