"""Live plot of each arm's cuff corrections during a policy rollout, as recap plots them from a bag afterwards. Top:
the policy engaged (/policy/both/engaged), the cuff squeezed (its switch, any squeeze, zero-g included), and the
squeeze steering the playing plan (/kinesthetic/{arm}/active). Bottom: how far that takes the TCP from the plan
(/kinesthetic/{arm}/offset, linear x y z). With the teleop's --torque the robot-side executor holds the correction and
publishes it (/robot/limb/{arm}/torque_correction: the target and the point it pulls the arm to), drawn as the TCP of
the second minus the TCP of the first. Third row: the torque each joint is commanded (/robot/limb/{arm}/joint_command,
torque mode only), so a fight or a ringing joint shows.

    python -m baxter_teleop.diagnostics.correction_plot              (both arms, the last 20 s)
    python -m baxter_teleop.diagnostics.correction_plot --arm left --window 30

A matplotlib window on Tk (X11, no OpenGL).
"""

import argparse
import collections
import threading
import time

import matplotlib

matplotlib.use('TkAgg')
import matplotlib.pyplot as plt  # noqa: E402
import rclpy  # noqa: E402
from baxter_core_msgs.msg import DigitalIOState, JointCommand  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402

from baxter_teleop.kinematics import ArmKinematics  # noqa: E402

REFRESH = 100  # ms between redraws
JOINTS = ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')
JOINT_COLORS = ('#1f5fd6', '#e8452c', '#10b981', '#f59e0b', '#7c3aed', '#0891b2', '#6b7280')
COLORS = {'x': '#1f5fd6', 'y': '#e8452c', 'z': '#10b981'}
FLAGS = {'policy engaged': '#9ca3af', 'cuff squeezed': '#e8452c', 'steering': '#1f5fd6'}  # drawn in this order


class Corrections:
    """The last `window` seconds of one arm's correction topics, filled from ROS callbacks."""

    def __init__(self, node, arm, window, start):
        self.window, self.start, self.lock = window, start, threading.Lock()
        self.flags = {name: collections.deque() for name in FLAGS}
        self.offset, self.torque = collections.deque(), collections.deque()
        node.create_subscription(Bool, '/policy/both/engaged', lambda m: self._flag('policy engaged', m.data), 10)
        cuff = f'/robot/digital_io/{arm}_lower_cuff/state'
        node.create_subscription(DigitalIOState, cuff, lambda m: self._flag('cuff squeezed', m.state), 10)
        node.create_subscription(Bool, f'/kinesthetic/{arm}/active', lambda m: self._flag('steering', m.data), 10)
        node.create_subscription(TwistStamped, f'/kinesthetic/{arm}/offset', self._on_offset, 10)
        self.arm, self.kinematics = arm, None
        node.create_subscription(JointTrajectory, f'/robot/limb/{arm}/torque_correction', self._on_torque, 10)
        self.names = [f'{arm}_{j}' for j in JOINTS]
        node.create_subscription(JointCommand, f'/robot/limb/{arm}/joint_command', self._on_command, 10)

    def _append(self, samples, value):
        now = time.monotonic() - self.start
        with self.lock:
            samples.append((now, value))
            while samples and samples[0][0] < now - self.window:
                samples.popleft()

    def _flag(self, name, value):
        self._append(self.flags[name], float(bool(value)))

    def _on_offset(self, msg):
        v = msg.twist.linear
        self._append(self.offset, (v.x, v.y, v.z))

    def _on_torque(self, msg):
        if len(msg.points) != 2:
            return
        self.kinematics = self.kinematics or ArmKinematics(self.arm)
        target, held = (self.kinematics.tcp(list(p.positions))[0] for p in msg.points)
        self._append(self.offset, tuple(float(h - t) for h, t in zip(held, target)))

    def _on_command(self, msg):
        if msg.mode == JointCommand.TORQUE_MODE and self.names[0] in msg.names:
            self._append(self.torque, tuple(msg.command[msg.names.index(n)] for n in self.names))

    def snapshot(self):
        with self.lock:
            return (
                {name: list(samples) for name, samples in self.flags.items()},
                list(self.offset),
                list(self.torque),
            )


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--arm', choices=('left', 'right', 'both'), default='both')
    p.add_argument('--window', type=float, default=20.0, help='s of history shown')
    args = p.parse_args()
    arms = ('left', 'right') if args.arm == 'both' else (args.arm,)
    rclpy.init()
    node = Node('correction_plot')
    start = time.monotonic()
    data = {arm: Corrections(node, arm, args.window, start) for arm in arms}
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    fig, axes = plt.subplots(
        3,
        len(arms),
        squeeze=False,
        sharex='col',
        figsize=(6 * len(arms), 7.5),
        gridspec_kw={'height_ratios': [1, 2, 2]},
    )
    lines = {}
    for col, arm in enumerate(arms):
        top, middle, bottom = axes[:, col]
        top.set_title(f'{arm} arm', loc='left', fontsize=10)
        top.set_ylim(-0.1, 1.25)
        top.set_yticks([0, 1])
        middle.set_title(f'{arm} correction: TCP off the plan', loc='left', fontsize=10)
        middle.set_ylabel('x, y, z [m]')
        bottom.set_title(f'{arm} commanded torque', loc='left', fontsize=10)
        bottom.set_ylabel('N m')
        bottom.set_xlabel('time [s]')
        lines[arm] = (
            {
                name: top.plot([], [], drawstyle='steps-post', color=c, lw=lw, label=name)[0]
                for (name, c), lw in zip(FLAGS.items(), (4, 2, 1.5))
            },
            [middle.plot([], [], color=c, label=k)[0] for k, c in COLORS.items()],
            [bottom.plot([], [], color=c, lw=1, label=j)[0] for j, c in zip(JOINTS, JOINT_COLORS)],
        )
        top.legend(loc='upper left', fontsize=8, frameon=False, ncol=3)
        middle.legend(loc='upper left', fontsize=8, frameon=False, ncol=3)
        bottom.legend(loc='upper left', fontsize=8, frameon=False, ncol=7)
        for ax in (top, middle, bottom):
            ax.grid(True, color='#e5e5e5')
    fig.tight_layout()

    def redraw(_):
        now = time.monotonic() - start
        for col, arm in enumerate(arms):
            flags, offset, torque = data[arm].snapshot()
            flag_lines, xyz, joints = lines[arm]
            for name, samples in flags.items():
                if samples:
                    t, v = zip(*samples)
                    flag_lines[name].set_data(t + (now,), v + (v[-1],))
            for row, samples, series in ((1, offset, xyz), (2, torque, joints)):
                if samples:
                    t, v = zip(*samples)
                    for i, line in enumerate(series):
                        line.set_data(t, [s[i] for s in v])
                    axes[row, col].relim()
                    axes[row, col].autoscale_view(scalex=False)
            axes[0, col].set_xlim(max(0.0, now - args.window), max(now, args.window))
        return []

    animation = FuncAnimation(fig, redraw, interval=REFRESH, cache_frame_data=False)  # noqa: F841
    plt.show()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
