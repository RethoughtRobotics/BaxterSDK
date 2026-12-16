"""Baxter's wrist cuff: squeezing it puts the arm in zero-g for guiding by hand, and its two buttons
drive the gripper (dash closes, circle opens), as baxter_examples gripper_cuff_control does for
kinesthetic demonstrations."""

import time

import baxter_interface

# s: a squeeze counts at once, a release only after the switch has read open this long. The switch chatters while
# held: of 193 open spells in the 2026-12-15 recordings, 50 lasted under 50 ms and 92 under 200 ms, and each false
# release jerked the arm. A person cannot let go and grip again much faster than a reaction time (~0.2 s), so a
# shorter open is the switch, not the hand; the cost is a release noticed 0.2 s late.
RELEASE_DEBOUNCE = 0.2


class Cuff:
    """One arm's cuff, read through baxter_interface.DigitalIO without waiting for the robot (the
    sim publishes no IO: the cuff then reads released and its buttons never press)."""

    def __init__(self, node, arm):
        self._squeeze = baxter_interface.DigitalIO(f'{arm}_lower_cuff', node, timeout=0)
        self._close = baxter_interface.DigitalIO(f'{arm}_upper_button', node, timeout=0)  # dash
        self._open = baxter_interface.DigitalIO(f'{arm}_lower_button', node, timeout=0)  # circle
        # Bound methods: Signal holds plain functions weakly.
        self._close.state_changed.connect(self._on_close)
        self._open.state_changed.connect(self._on_open)
        self._pressed = None  # 'close' or 'open', pressed since the last take_button()
        self._clock = time.monotonic
        self._last_closed = -float('inf')

    @property
    def squeezed(self):
        """Squeezed now, or released for less than RELEASE_DEBOUNCE."""
        now = self._clock()
        if self._squeeze.state:
            self._last_closed = now
        return now - self._last_closed < RELEASE_DEBOUNCE

    @property
    def held(self):
        """Squeezed now, with no debounce: the hand's own state, for what must stop the instant it lets go."""
        return bool(self._squeeze.state)

    def take_button(self):
        """The gripper button pressed since the last call ('close', 'open'), or None."""
        pressed, self._pressed = self._pressed, None
        return pressed

    def _on_close(self, state):
        if state:
            self._pressed = 'close'

    def _on_open(self, state):
        if state:
            self._pressed = 'open'
