"""A slider for Baxter's own arm stiffness, and a STOP button that puts it back to full.

Baxter's realtime loop (InteractionReflexController, 100 Hz on the robot) takes /robot/limb/<arm>/command_stiffness,
a std_msgs/UInt32 percentage, and reports /robot/limb/<arm>/stiffness. Neither is in Rethink's SDK documentation; the
names come from the robot's own plugin library and its live topic list. This window tries it: run a held pose first
(follow_probe --hold), then lower the slider while pushing on the arm.

    python -m baxter_teleop.diagnostics.stiffness_slider --arm left

The slider's value is republished at PUBLISH_RATE, so the robot sees it whether it latches commands or not. STOP,
closing the window and Ctrl-C all send 100 before the window goes. While the box is ticked, Baxter's contact safety
and collision avoidance are suppressed at the same rate (a soft arm moves in ways both read as a collision); nothing
then stops the arm from hitting the body or the other arm.
"""

import argparse
import signal
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, UInt32

FULL = 100  # %, Baxter's own stiffness at rest (read from /robot/limb/<arm>/stiffness)
PUBLISH_RATE = 20  # Hz
RESTORE_REPEATS = 5  # messages of FULL sent on STOP or exit, so one lost message does not leave the arm soft


class StiffnessSlider:
    def __init__(self, root, node, arm):
        self.root, self.node = root, node
        self.publisher = node.create_publisher(UInt32, f'/robot/limb/{arm}/command_stiffness', 10)
        self.suppressors = [
            node.create_publisher(Empty, f'/robot/limb/{arm}/{name}', 1)
            for name in ('suppress_contact_safety', 'suppress_collision_avoidance')
        ]
        self.value = tk.IntVar(value=FULL)
        self.suppress = tk.BooleanVar(value=True)
        tk.Label(root, text=f'{arm} arm stiffness (%)', font=('TkDefaultFont', 14)).pack(padx=16, pady=(12, 0))
        tk.Scale(root, from_=0, to=FULL, orient='horizontal', length=520, variable=self.value).pack(padx=16)
        tk.Checkbutton(root, text='suppress contact safety and collision avoidance', variable=self.suppress).pack(
            padx=16, anchor='w'
        )
        tk.Button(
            root,
            text='STOP  (back to 100)',
            font=('TkDefaultFont', 18, 'bold'),
            bg='#c00000',
            fg='white',
            activebackground='#ff2020',
            relief='flat',
            height=2,
            command=self.stop,
        ).pack(fill='x', padx=16, pady=16)
        self.tick()

    def send(self, value):
        self.publisher.publish(UInt32(data=int(value)))

    def tick(self):
        self.send(self.value.get())
        if self.suppress.get():
            for suppressor in self.suppressors:
                suppressor.publish(Empty())
        rclpy.spin_once(self.node, timeout_sec=0)
        self.root.after(int(1000 / PUBLISH_RATE), self.tick)

    def stop(self):
        self.value.set(FULL)
        for _ in range(RESTORE_REPEATS):
            self.send(FULL)
        self.node.get_logger().info('Stiffness back to 100')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--arm', default='left', choices=('left', 'right'))
    args = p.parse_args()
    rclpy.init()
    node = Node('stiffness_slider')
    root = tk.Tk()
    root.title(f'Baxter stiffness: {args.arm}')
    slider = StiffnessSlider(root, node, args.arm)

    def close(*_):
        slider.stop()
        root.destroy()

    root.protocol('WM_DELETE_WINDOW', close)
    signal.signal(signal.SIGINT, close)
    signal.signal(signal.SIGTERM, close)
    root.mainloop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
