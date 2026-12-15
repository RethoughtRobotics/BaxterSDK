"""Two sliders for the follow share a of a running follow_probe (or teleop): steer_follow_arm (s0 to e1) and
steer_follow_wrist (w0 to w2), from 0 (the arm holds the plan) to the node's max_follow (1: it floats while
held). Follow is explained in inputs/steer.py.

    python -m baxter_teleop.diagnostics.follow_sliders            (sets /follow_probe)
    python -m baxter_teleop.diagnostics.follow_sliders --node /left_arm_ee_teleop

A plain Tk window (X11, no OpenGL). Each slider sends its value when it stops moving; the label shows what the
node last confirmed, so a value that did not arrive is visible.
"""

import argparse
import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

SHARES = ('steer_follow_arm', 'steer_follow_wrist')
SEND_AFTER = 150  # ms without a move before a value is sent
SPIN_EVERY = 20  # ms between ROS spins from the Tk loop


class Sliders:
    def __init__(self, root, node, client, top):
        self.node, self.client, self.pending = node, client, {}
        self.confirmed = {name: tk.StringVar(value='?') for name in SHARES}
        for row, name in enumerate(SHARES):
            tk.Label(root, text=name, font=('TkDefaultFont', 12)).grid(row=2 * row, column=0, sticky='w', padx=12)
            tk.Label(root, textvariable=self.confirmed[name], font=('TkDefaultFont', 12)).grid(
                row=2 * row, column=1, sticky='e', padx=12
            )
            scale = tk.Scale(
                root,
                from_=0.0,
                to=top,
                resolution=0.01,
                orient='horizontal',
                length=480,
                command=lambda value, name=name: self.moved(root, name, float(value)),
            )
            scale.grid(row=2 * row + 1, column=0, columnspan=2, padx=12, pady=(0, 12))
            setattr(self, name, scale)
        self.read()

    def read(self):
        """Start each slider where the node is now."""
        future = self.client.get_parameters(list(SHARES))
        future.add_done_callback(self.got)

    def got(self, future):
        for name, value in zip(SHARES, future.result().values):
            getattr(self, name).set(value.double_value)
            self.confirmed[name].set(f'{value.double_value:.2f}')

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
        self.confirmed[name].set(f'{value:.2f}' if ok else 'refused')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--node', default='/follow_probe', help='the node whose follow shares to set')
    args = p.parse_args()
    rclpy.init()
    node = Node('follow_sliders')
    client = AsyncParameterClient(node, args.node)
    if not client.wait_for_services(timeout_sec=5.0):
        raise SystemExit(f'{args.node} is not running')
    described = client.describe_parameters([SHARES[0]])
    rclpy.spin_until_future_complete(node, described, timeout_sec=5.0)
    top = described.result().descriptors[0].floating_point_range[0].to_value
    root = tk.Tk()
    root.title(f'follow share a: {args.node}')
    Sliders(root, node, client, top)

    def spin():
        rclpy.spin_once(node, timeout_sec=0)
        root.after(SPIN_EVERY, spin)

    root.after(SPIN_EVERY, spin)
    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
