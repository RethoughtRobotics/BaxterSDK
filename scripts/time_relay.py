#!/usr/bin/env python3
"""NTP for this PC, whose network drops NTP: chrony asks 127.0.0.1:PORT, and each request goes over one persistent ssh
connection to HOST, which sends it on to an NTP server and returns the answer.

The policy server (on HOST's network) and this PC must agree within 50 ms (rethought_ai remote-policy rule); with every
public NTP server unreachable from here, chrony fell back to its own clock and drifted 140 ms from the GPU machine.
The relay adds the ssh round trip to each measurement, which chrony sees as path delay; only its asymmetry (a few ms
on the campus network) becomes offset error.

Run by the time-relay systemd user service (scripts/install_time_relay.sh), which restarts it if ssh drops.
  time_relay.py --host SSH_HOST [--port 11123] [--server ntp.ubuntu.com]
"""

import argparse
import base64
import socket
import subprocess
import sys

PACKET = 48  # an NTP packet without extensions
REMOTE = """
import socket, sys
out, inp = sys.stdout.buffer, sys.stdin.buffer
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(1.0)
while True:
    p = inp.read(48)
    if len(p) < 48:
        break
    try:
        s.sendto(p, (sys.argv[1], 123))
        r = s.recvfrom(48)[0][:48].ljust(48, b'\\0')
    except OSError:
        r = bytes(48)  # no answer: chrony counts a lost sample
    out.write(r)
    out.flush()
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--host', required=True, help='an ssh host whose network reaches NTP')
    parser.add_argument('--port', type=int, default=11123)
    parser.add_argument('--server', default='ntp.ubuntu.com')
    args = parser.parse_args()
    ssh = subprocess.Popen(
        # The remote program base64-encoded: one word the remote shell passes through unchanged.
        [
            'ssh',
            '-o',
            'BatchMode=yes',
            '-o',
            'ServerAliveInterval=15',
            args.host,
            'python3',
            '-u',
            '-c',
            f'"import base64; exec(base64.b64decode(\'{base64.b64encode(REMOTE.encode()).decode()}\'))"',
            args.server,
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    )
    local = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    local.bind(('127.0.0.1', args.port))
    while True:
        packet, sender = local.recvfrom(1024)
        if len(packet) < PACKET:
            continue
        ssh.stdin.write(packet[:PACKET])
        ssh.stdin.flush()
        answer = ssh.stdout.read(PACKET)
        if len(answer) < PACKET:  # ssh ended: exit, the service restarts the relay
            sys.exit('ssh to the NTP host ended')
        if any(answer):
            local.sendto(answer, sender)


if __name__ == '__main__':
    main()
