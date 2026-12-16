"""Robot-side torque loop for one arm. Run in the bridge container (ROS1, next to Baxter).

Follows /robot/limb/<arm>/torque_target (the teleop with --torque: the setpoint and its motion's torque ff):
    tau = clip(K (x - q) + (1 - s) ff, MAX_PULL) + D (x' - qd),   Baxter adds gravity compensation
The target is brought to now along its velocity (it carries the wall time it was made: same machine).
x moves by the target's steps, scaled by 1 - s while the cuff is held. Held, x also trails the arm,
so the hand moves it. Released, x starts at the arm and returns to the target; the target's steps fade back in over FADE. x never runs more than MAX_PULL / K ahead of the arm.
No target for 0.1 s: position hold. An empty target: let go at once, no hold (the sender holds the arm). torque_correction carries (the target, x) while the cuff is held, (the target, the target) otherwise.
s comes from torque_slider.py over UDP. Runs at Baxter's 100 Hz joint state: raising it loads the bridge.
"""

import argparse
import socket
import time

import numpy as np
import rospy
from baxter_core_msgs.msg import DigitalIOState, JointCommand
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')
K = np.array([130.0] * 4 + [30.0, 30.0, 10.0])  # N m/rad; w2 carries only the gripper: 30 rings it
D = np.array([6.0] * 4 + [0.5, 0.5, 0.3])  # N m s/rad, on the velocity error
TRAIL = np.array([0.05] * 4 + [0.01] * 3)  # s, held x behind the arm: a drag of K TRAIL at s = 1
WRIST = np.array([0.0] * 4 + [1.0] * 3)  # wrist damping fades with s
MAX_AGE = 0.05  # s, the most a target is carried forward
MAX_PULL = 10.0  # N m, the policy's: spring and feedforward
LIMIT = np.array([25.0] * 4 + [8.0] * 3)  # N m, total
FADE = 2.0  # s, the plan's steps fade back in after a release
RETURN = 2.0  # s, time constant of released x back to the target
STALE = 0.1  # s
DEBOUNCE = 0.2  # s
SHOW = 0.04  # s between torque_correction messages
SUPPRESS = 0.05  # s, Baxter drops a suppression after 0.2 s without one


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--arm', default='left')
    p.add_argument('--slider-port', type=int, default=5005)
    a = p.parse_args()
    names = [f'{a.arm}_{j}' for j in JOINTS]
    ns = f'/robot/limb/{a.arm}/'

    rospy.init_node(f'{a.arm}_torque_executor', disable_signals=True)
    command = rospy.Publisher(ns + 'joint_command', JointCommand, queue_size=1, tcp_nodelay=True)
    correction = rospy.Publisher(ns + 'torque_correction', JointTrajectory, queue_size=1)
    suppress = [
        rospy.Publisher(ns + t, Empty, queue_size=1)
        for t in ('suppress_cuff_interaction', 'suppress_contact_safety', 'suppress_collision_avoidance')
    ]
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', a.slider_port))
    udp.setblocking(False)

    st = {
        'vel': np.zeros(7),
        'acc': np.zeros(7),
        'made': 0.0,
        'ff': np.zeros(7),
        'goal': None,
        'goal_at': 0.0,
        'squeezed_at': 0.0,
        'slider': 0.0,
        's': 0.0,
        'x': None,
        'last_goal': None,
        'at': None,
        'suppressed_at': 0.0,
        'shown_at': 0.0,
        'held': False,
        'fade': 1.0,
    }

    def on_target(msg):
        if not msg.positions:  # let go now: the sender commands the arm in position mode from here
            st['goal'], st['x'] = None, None
            return
        st['goal'], st['vel'], st['acc'], st['ff'] = (
            np.array(v) for v in (msg.positions, msg.velocities, msg.accelerations, msg.effort)
        )
        st['made'] = msg.time_from_start.to_sec()
        st['goal_at'] = time.time()

    def on_cuff(msg):
        if msg.state == DigitalIOState.PRESSED:
            st['squeezed_at'] = time.time()

    def on_state(msg):
        if names[0] not in msg.name:
            return
        i = [msg.name.index(n) for n in names]
        q, qd = np.array(msg.position)[i], np.array(msg.velocity)[i]
        now = time.time()
        dt = 0.0 if st['at'] is None else min(now - st['at'], 0.01)
        st['at'] = now

        if st['goal'] is None or now - st['goal_at'] > STALE:
            if st['x'] is not None:
                command.publish(JointCommand(mode=JointCommand.POSITION_MODE, command=q.tolist(), names=names))
            st['x'] = None
            return
        if st['x'] is None:
            st['x'], st['last_goal'] = q.copy(), None

        try:
            while True:
                st['slider'] = min(max(float(udp.recv(64)), 0.0), 1.0)
        except (BlockingIOError, ValueError):
            pass
        held = now - st['squeezed_at'] < DEBOUNCE
        if st['held'] and not held:
            st['x'], st['fade'] = q.copy(), 0.0  # every release starts where the hand let go, at any s
        st['held'] = held
        st['s'] += np.clip((st['slider'] if held else 0.0) - st['s'], -dt, dt)
        s = st['s']
        age = min(max(now - st['made'], 0.0), MAX_AGE)
        goal = st['goal'] + st['vel'] * age + 0.5 * st['acc'] * age**2
        vel = st['vel'] + st['acc'] * age

        last = goal if st['last_goal'] is None else st['last_goal']
        st['fade'] = min(st['fade'] + dt / FADE, 1.0)  # a plan's jump after a release arrives by RETURN instead
        x = st['x'] + (1.0 - s) * st['fade'] * (goal - last)
        if held:
            x += (q - x) * np.minimum(1.0, s * dt / TRAIL)
        else:
            x += (goal - x) * dt / RETURN
        reach = MAX_PULL / K  # anti-windup: a blocked arm finds x waiting here, so no whip when it is let go
        x = q + np.clip(x - q, -reach, reach)
        xd = (1.0 - s) * vel + s * qd  # damping acts on (1 - s) of the plan's velocity error
        st['x'], st['last_goal'] = x, goal

        pull = np.clip(K * (x - q) + (1.0 - s) * st['ff'], -MAX_PULL, MAX_PULL)  # damping is never clipped
        tau = np.clip(pull + D * (1.0 - WRIST * s) * (xd - qd), -LIMIT, LIMIT)
        command.publish(JointCommand(mode=JointCommand.TORQUE_MODE, command=tau.tolist(), names=names))
        if now - st['shown_at'] > SHOW:  # the hand's correction: points = (the target, x), x = target unless held
            st['shown_at'] = now
            correction.publish(
                JointTrajectory(
                    joint_names=names,
                    points=[JointTrajectoryPoint(positions=v.tolist()) for v in (goal, x if held else goal)],
                )
            )
        if now - st['suppressed_at'] > SUPPRESS:
            st['suppressed_at'] = now
            for pub in suppress:
                pub.publish(Empty())

    rospy.Subscriber(ns + 'torque_target', JointTrajectoryPoint, on_target, queue_size=1, tcp_nodelay=True)
    rospy.Subscriber(f'/robot/digital_io/{a.arm}_lower_cuff/state', DigitalIOState, on_cuff, queue_size=1)
    rospy.Subscriber('/robot/joint_states', JointState, on_state, queue_size=1, tcp_nodelay=True)
    rospy.spin()


if __name__ == '__main__':
    main()
