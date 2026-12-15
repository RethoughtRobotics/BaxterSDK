"""Sliders for the follow loop of a running follow_probe (or teleop), see inputs/steer.py:

    steer_follow_arm, steer_follow_wrist   share a: 0 the arm holds the plan, 1 it floats while held
    steer_follow_cutoff                    Hz: how fast the setpoint catches up with the arm (less drag, more buzz)
    steer_follow_max_rate                  rad/s per joint: the fastest the setpoint follows a push
    steer_follow_max_offset                rad per joint: how far from the plan before the spring comes back
    steer_follow_feedforward               0 to 1: the setpoint's velocity goes out too, so the joints stop braking
    steer_follow_feedforward_cutoff        Hz: that velocity's low-pass (lower is quieter, higher is quicker)
    authority                              follow_probe --authority: 0 stiff, 1 zero-g while squeezed, the only
                                           slider shown then with return_time (s, the handback after release)

    python -m baxter_teleop.diagnostics.follow_sliders            (sets /follow_probe)
    python -m baxter_teleop.diagnostics.follow_sliders --node /left_arm_ee_teleop

A plain Tk window (X11, no OpenGL). Each slider's range is the parameter's own; a value is sent when its slider
stops moving, and the number beside it is what the node confirmed, so a value that did not arrive is visible.
"""

import argparse
import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

NAMES = (
    'steer_follow_arm',
    'steer_follow_wrist',
    'steer_follow_cutoff',
    'steer_follow_max_rate',
    'steer_follow_max_offset',
    'steer_follow_feedforward',
    'steer_follow_feedforward_cutoff',
)
AUTHORITY = 'authority'  # a node with it runs --authority: its only slider, the follow loop is off there
STEPS = 200  # slider positions across each range
SEND_AFTER = 150  # ms without a move before a value is sent
SPIN_EVERY = 20  # ms between ROS spins from the Tk loop


class Sliders:
    def __init__(self, root, client, ranges):
        self.client, self.pending, self.scales = client, {}, {}
        self.confirmed = {name: tk.StringVar(value='?') for name in ranges}
        for row, (name, (low, high)) in enumerate(ranges.items()):
            tk.Label(root, text=name, font=('TkDefaultFont', 12)).grid(row=2 * row, column=0, sticky='w', padx=12)
            tk.Label(root, textvariable=self.confirmed[name], font=('TkDefaultFont', 12)).grid(
                row=2 * row, column=1, sticky='e', padx=12
            )
            scale = tk.Scale(
                root,
                from_=low,
                to=high,
                resolution=(high - low) / STEPS,
                orient='horizontal',
                length=480,
                command=lambda value, name=name: self.moved(root, name, float(value)),
            )
            scale.grid(row=2 * row + 1, column=0, columnspan=2, padx=12, pady=(0, 10))
            self.scales[name] = scale
        if AUTHORITY in ranges:  # follow_probe --authority: STOP sets 0 and ends the probe (stiffness back to 100)
            tk.Button(
                root,
                text='STOP',
                font=('TkDefaultFont', 18, 'bold'),
                bg='#c00000',
                fg='white',
                activebackground='#ff2020',
                relief='flat',
                height=2,
                command=self.stop,
            ).grid(row=2 * len(ranges), column=0, columnspan=2, sticky='ew', padx=12, pady=12)
        future = client.get_parameters(list(ranges))
        future.add_done_callback(lambda f: self.got(list(ranges), f))

    def stop(self):
        self.scales[AUTHORITY].set(0.0)
        self.client.set_parameters([
            Parameter(AUTHORITY, Parameter.Type.DOUBLE, 0.0),
            Parameter('stop', Parameter.Type.BOOL, True),
        ])
        self.confirmed[AUTHORITY].set('STOPPED')

    def got(self, names, future):
        """Start each slider where the node is now."""
        for name, value in zip(names, future.result().values):
            self.scales[name].set(value.double_value)
            self.confirmed[name].set(f'{value.double_value:.3g}')

    def moved(self, root, name, value):
        if name in self.pending:
            root.after_cancel(self.pending[name])
        self.pending[name] = root.after(SEND_AFTER, lambda: self.send(name, value))

    def send(self, name, value):
        self.pending.pop(name, None)
        future = self.client.set_parameters([Parameter(name, Parameter.Type.DOUBLE, value)])
        future.add_done_callback(lambda f: self.sent(name, value, f))

    def sent(self, name, value, future):
        ok = all(result.successful for result in future.result().results)
        self.confirmed[name].set(f'{value:.3g}' if ok else 'refused')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--node', default='/follow_probe', help='the node whose follow loop to set')
    args = p.parse_args()
    rclpy.init()
    node = Node('follow_sliders')
    client = AsyncParameterClient(node, args.node)
    if not client.wait_for_services(timeout_sec=5.0):
        raise SystemExit(f'{args.node} is not running')
    listed = client.list_parameters([*NAMES, AUTHORITY, 'return_time'], depth=1)
    rclpy.spin_until_future_complete(node, listed, timeout_sec=5.0)
    found = listed.result().result.names
    names = [AUTHORITY, 'return_time'] if AUTHORITY in found else [n for n in NAMES if n in found]
    described = client.describe_parameters(names)
    rclpy.spin_until_future_complete(node, described, timeout_sec=5.0)
    ranges = {
        name: (d.floating_point_range[0].from_value, d.floating_point_range[0].to_value)
        for name, d in zip(names, described.result().descriptors)
    }
    root = tk.Tk()
    root.title(f'follow loop: {args.node}')
    Sliders(root, client, ranges)

    def spin():
        rclpy.spin_once(node, timeout_sec=0)
        root.after(SPIN_EVERY, spin)

    root.after(SPIN_EVERY, spin)
    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
