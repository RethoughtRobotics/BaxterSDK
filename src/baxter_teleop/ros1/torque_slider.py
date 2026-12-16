"""A slider for torque_probe.py's share s (0: the spring at full K, 1: damping only), sent over UDP on localhost to
each port given (one probe per arm)."""

import socket
import sys
import tkinter as tk

ports = [int(port) for port in sys.argv[1:]] or [5005]
udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
root = tk.Tk()
root.title('torque share')
value = tk.DoubleVar(value=1.0)  # the executor's default: a held arm follows the hand


def send():
    for port in ports:
        udp.sendto(f'{value.get():.3f}'.encode(), ('127.0.0.1', port))
    root.after(50, send)  # resent at 20 Hz, so a probe started later picks it up


tk.Label(root, text='0 policy spring  ...  1 hand (damping only)').pack(padx=16, pady=(12, 0))
tk.Scale(root, variable=value, from_=0.0, to=1.0, resolution=0.01, orient='horizontal', length=420).pack(padx=16)
tk.Button(root, text='STIFF (0)', command=lambda: value.set(0.0)).pack(pady=(4, 12))
send()
root.mainloop()
