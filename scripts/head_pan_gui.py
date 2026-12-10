#!/usr/bin/env python3
"""Tkinter slider that pans Baxter's head."""

import os
import signal
import tkinter as tk

import rclpy

import baxter_interface

PIDFILE = '/tmp/head_pan_gui.pid'


def kill_previous():
    try:
        pid = int(open(PIDFILE).read())
        os.kill(pid, signal.SIGTERM)
    except (FileNotFoundError, ValueError, ProcessLookupError, PermissionError):
        pass
    with open(PIDFILE, 'w') as f:
        f.write(str(os.getpid()))


def main():
    kill_previous()
    rclpy.init()
    node = rclpy.create_node('head_pan_gui')
    head = baxter_interface.Head(node)

    root = tk.Tk()
    root.title('Head Pan')

    slider = tk.Scale(
        root,
        from_=-1.5,
        to=1.5,
        resolution=0.01,
        orient=tk.HORIZONTAL,
        length=400,
        label='pan (rad)',
    )
    slider.set(head.pan())
    slider.pack(padx=10, pady=10)

    def tick():
        head.set_pan(float(slider.get()), speed=0.3, timeout=0)
        rclpy.spin_once(node, timeout_sec=0)
        root.after(10, tick)

    root.after(10, tick)

    def shutdown():
        root.destroy()
        try:
            os.remove(PIDFILE)
        except OSError:
            pass
        rclpy.shutdown()

    root.protocol('WM_DELETE_WINDOW', shutdown)
    root.mainloop()


if __name__ == '__main__':
    main()
