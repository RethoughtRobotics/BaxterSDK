"""inputs/cuff.py: the squeeze, debounced on release."""

import types

from baxter_teleop.inputs.cuff import RELEASE_DEBOUNCE, Cuff


def cuff():
    c = Cuff.__new__(Cuff)
    c._squeeze = types.SimpleNamespace(state=False)
    c._last_closed, c._now = -float('inf'), 0.0
    c._clock = lambda: c._now
    return c


def test_a_squeeze_counts_at_once():
    c = cuff()
    assert not c.squeezed
    c._squeeze.state = True
    assert c.squeezed


def test_a_short_open_while_held_is_not_a_release():
    c = cuff()
    c._squeeze.state = True
    assert c.squeezed
    c._squeeze.state, c._now = False, 0.005
    assert c.squeezed
    c._now = RELEASE_DEBOUNCE - 0.01
    assert c.squeezed


def test_a_release_counts_after_the_debounce():
    c = cuff()
    c._squeeze.state = True
    assert c.squeezed
    c._squeeze.state, c._now = False, RELEASE_DEBOUNCE + 0.01
    assert not c.squeezed
