"""Torque-mode probe for one Baxter arm, run as a ROS1 node next to the robot (the bridge container), not over Zenoh.

Each joint state (1 kHz, /robot/joint_state_publish_rate) it sends TORQUE_MODE torques; Baxter adds its own gravity
compensation. Two phases, logged to an .npz:
  pulse    the arm free (zero torque) but for `pulse` N m on one joint for `pulse_time` s: the delay from the first
           torque sent to the joint's first motion is the loop's round trip
  damping  tau = -D qd for `seconds`, the hand on the arm: zero-g with a light drag if the loop is stable
  circle   with --stiffness K: tau = K (target - q) + D (target' - qd); the plan is the start pose plus a joint circle of
           --circle rad on s0 (sine) and e1 (cosine minus 1), period --period, its radius ramped in over a period, and
           the target follows the plan's deltas (see on_state)
Torques are clipped to MAX_TORQUE. On exit it sends one POSITION_MODE command at the measured pose, so the arm holds
there; with no command at all Baxter's joint_command_timeout does the same.
"""

import argparse
import socket
import time

import numpy as np
import rospy
from baxter_core_msgs.msg import DigitalIOState, JointCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, UInt16

MAX_TORQUE = 5.0  # N m per joint
LIMIT = np.array([25.0] * 4 + [8.0] * 3)  # N m, total
RELEASE_DEBOUNCE = 0.2  # s, as inputs/cuff.py
# s: the held target's lag behind the arm at s = 1, a drag of K RELAX (a spring in series with a damper: passive);
# the wrist's half as long, so its drag at s = 1 is 0.25 N m s/rad at K 10
RELAX = np.r_[[0.05] * 4, [0.025] * 3]
WRIST = np.r_[[0.0] * 4, [1.0] * 3]
JOINTS = ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--arm', default='left')
    p.add_argument('--damping', type=float, default=0.0, help='N m s/rad, shoulder (s0, s1)')
    p.add_argument('--elbow-damping', type=float, default=None, help='N m s/rad, e0, e1 (default: --damping)')
    p.add_argument('--seconds', type=float, default=5.0)
    p.add_argument('--pulse', type=float, default=0.0, help='N m on --pulse-joint before the damping phase')
    p.add_argument('--pulse-joint', default='s0')
    p.add_argument('--pulse-time', type=float, default=0.1)
    p.add_argument('--stiffness', type=float, default=0.0, help='N m/rad toward the target, shoulder and elbow')
    p.add_argument('--wrist-stiffness', type=float, default=None, help='N m/rad, wrist (default: --stiffness)')
    p.add_argument('--wrist-damping', type=float, default=None, help='N m s/rad, wrist (default: --damping)')
    p.add_argument('--circle', type=float, default=0.0, help='rad, the joint circle radius')
    p.add_argument('--period', type=float, default=4.0)
    p.add_argument('--slider-port', type=int, default=0, help='UDP port for the share s (torque_slider.py): K (1 - s)')
    p.add_argument('--max-torque', type=float, default=MAX_TORQUE, help='N m per joint')
    p.add_argument('--rate', type=int, default=1000, help="Hz, Baxter's joint state rate (all of the robot)")
    p.add_argument('--out', default='/tmp/torque_probe.npz')
    a = p.parse_args()
    names = [f'{a.arm}_{j}' for j in JOINTS]
    # the wrist is far lighter: the same gains ring it ~3x faster, past what the ~28 ms round trip allows
    wrist = lambda value, arm: arm if value is None else value  # noqa: E731
    K = np.r_[[a.stiffness] * 4, [wrist(a.wrist_stiffness, a.stiffness)] * 3]
    D = np.r_[[a.damping] * 2, [wrist(a.elbow_damping, a.damping)] * 2, [wrist(a.wrist_damping, a.damping)] * 3]
    rospy.init_node('torque_probe', anonymous=True, disable_signals=True)
    rate = rospy.Publisher('/robot/joint_state_publish_rate', UInt16, queue_size=1, latch=True)
    command = rospy.Publisher(f'/robot/limb/{a.arm}/joint_command', JointCommand, queue_size=1, tcp_nodelay=True)
    # Baxter's cuff zero-g would override these torques, and a hand's push reads as a collision
    suppress = [
        rospy.Publisher(f'/robot/limb/{a.arm}/{topic}', Empty, queue_size=1)
        for topic in ('suppress_cuff_interaction', 'suppress_contact_safety', 'suppress_collision_avoidance')
    ]
    log, state = [], {'q': None, 'n': 0, 'share': 0.0, 's': 0.0, 'at': None, 'squeezed_at': -1.0}

    def on_cuff(msg):
        if msg.state == DigitalIOState.PRESSED:
            state['squeezed_at'] = time.time()

    rospy.Subscriber(f'/robot/digital_io/{a.arm}_lower_cuff/state', DigitalIOState, on_cuff, queue_size=1)
    udp = None
    if a.slider_port:
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind(('127.0.0.1', a.slider_port))
        udp.setblocking(False)
    phase = {'start': None, 'pulse_end': None, 'end': None}
    k = names.index(f'{a.arm}_{a.pulse_joint}')

    def on_state(msg):
        if names[0] not in msg.name:
            return
        i = [msg.name.index(n) for n in names]
        q, qd, effort = (np.array(x)[i] for x in (msg.position, msg.velocity, msg.effort))
        now = time.time()
        state['q'] = q
        if phase['start'] is None or now > phase['end']:
            return
        if state.get('q0') is None:
            state['q0'] = q.copy()
        t = now - phase['start']
        if udp is not None:
            try:
                while True:
                    state['share'] = min(max(float(udp.recv(64)), 0.0), 1.0)
            except (BlockingIOError, ValueError):
                pass
        # the slider acts only while the cuff is squeezed (released for RELEASE_DEBOUNCE, as the teleop's Cuff); let go,
        # the spring comes back and holds the arm on the target instead of leaving it to the gravity model's drift
        held = now - state['squeezed_at'] < RELEASE_DEBOUNCE
        step = 0.0 if state['at'] is None else now - state['at']  # s moves at 1/s: no spring steps
        state['s'] += float(np.clip((state['share'] if held else 0.0) - state['s'], -step, step))
        state['at'] = now
        angle, radius = 2 * np.pi * t / a.period, a.circle * min(t / a.period, 1.0)
        plan = state['q0'].copy()
        plan[0] += radius * np.sin(angle)
        plan[3] += radius * (np.cos(angle) - 1.0)
        # The policy acts by its deltas: the target takes (1 - s) of each plan step from wherever it is, so the pull is
        # the plan's motion over one step, never how far the plan has run ahead. Squeezed, the target also relaxes
        # onto the arm at rate s / RELAX: the hand moves it, and a lagging target is damping, never a lead.
        if state.get('target') is None:
            state['target'], state['plan'] = q.copy(), plan
        target = state['target'] + (1.0 - state['s']) * (plan - state['plan'])
        target += (q - target) * np.minimum(1.0, state['s'] * step / RELAX)
        rate = (target - state['target']) / step if step > 0 else np.zeros(7)
        state['target'], state['plan'] = target, plan
        tau = np.zeros(7)
        if now < phase['pulse_end']:
            tau[k] = a.pulse
        else:
            # the wrist's damping fades with s: at 1 only the passive target lag drags it; released it is back in full
            tau = K * (target - q) + D * (1.0 - WRIST * state['s']) * (np.clip(rate, -2.0, 2.0) - qd)
        if now >= phase['pulse_end']:  # the spring's pull capped, damping never
            tau = np.clip(K * (target - q), -a.max_torque, a.max_torque) + (tau - K * (target - q))
        tau = np.clip(tau, -LIMIT, LIMIT)
        command.publish(JointCommand(mode=JointCommand.TORQUE_MODE, command=tau.tolist(), names=names))
        state['n'] += 1
        if state['n'] % 20 == 0:  # Baxter's suppress topics need more than 5 Hz
            for publisher in suppress:
                publisher.publish(Empty())
        log.append([now, *q, *qd, *effort, *tau, *target, state['s']])

    rospy.Subscriber('/robot/joint_states', JointState, on_state, queue_size=1, tcp_nodelay=True)
    rate.publish(UInt16(a.rate))
    time.sleep(1.0)
    now = time.time()
    phase.update(start=now, pulse_end=now + (a.pulse_time if a.pulse else 0.0), end=now + a.pulse_time + a.seconds)
    time.sleep(phase['end'] - now + 0.05)
    phase['start'] = None
    if state['q'] is not None:
        command.publish(JointCommand(mode=JointCommand.POSITION_MODE, command=state['q'].tolist(), names=names))
    rate.publish(UInt16(100))
    time.sleep(0.3)
    np.savez(a.out, log=np.array(log), names=names, args=str(vars(a)))
    print(f'{len(log)} commands in {a.pulse_time + a.seconds:.2f} s, saved {a.out}')


if __name__ == '__main__':
    main()
