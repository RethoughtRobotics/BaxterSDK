#!/usr/bin/env python3

# Copyright (c) 2013-2015, Rethink Robotics
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the Rethink Robotics nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Tool to tuck/untuck Baxter's arms to/from the shipping pose."""

import argparse

import rclpy
from baxter_core_msgs.msg import CollisionAvoidanceState  # noqa: I100
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, Empty

import baxter_interface  # noqa: I100
from baxter_interface import sync
from baxter_interface.limb import step_joint_positions


class Tuck(object):
    """Supervisor for Baxter arm tuck and untuck motions."""

    def __init__(self, node, tuck_cmd, arm=None):
        self._node = node
        self._done = False
        self._arm_filter = arm  # None means both, 'left' or 'right' means only that arm
        self._limbs = (arm,) if arm else ('left', 'right')
        self._arms = {
            'left': baxter_interface.Limb('left', node),
            'right': baxter_interface.Limb('right', node),
        }
        self._tuck = tuck_cmd
        self._period = 1.0 / 50.0  # 50 Hz smooth position ramp
        self._head = None
        self._head_centered = True
        self._tuck_threshold = 0.2  # radians
        self._untuck_threshold = 0.04  # radians
        self._peak_angle = -1.6  # radians
        self._arm_state = {
            'tuck': {'left': 'none', 'right': 'none'},
            'collide': {'left': False, 'right': False},
            'flipped': {'left': False, 'right': False},
        }
        self._joint_moves = {
            'tuck': {
                'left': [-1.0, -2.07, 3.0, 2.55, 0.0, 0.01, 0.0],
                'right': [1.0, -2.07, -3.0, 2.55, -0.0, 0.01, 0.0],
            },
            'untuck': baxter_interface.settings.UNTUCK_POSITIONS,
        }

        self._collide_subs = [
            self._node.create_subscription(
                CollisionAvoidanceState,
                f'robot/limb/{limb}/collision_avoidance_state',
                lambda msg, arm_name=limb: self._update_collision(msg, arm_name),
                10,
            )
            for limb in self._limbs
        ]

        # Strict QoS to push through ros1_bridge at high frequency
        # depth=1 prevents the bridge from batching Empty messages
        bridge_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._disable_pub = {
            'left': self._node.create_publisher(
                Empty,
                'robot/limb/left/suppress_collision_avoidance',
                bridge_qos,
            ),
            'right': self._node.create_publisher(
                Empty,
                'robot/limb/right/suppress_collision_avoidance',
                bridge_qos,
            ),
        }
        self._rs = baxter_interface.RobotEnable(self._node)
        self._enable_pub = self._node.create_publisher(Bool, 'robot/set_super_enable', bridge_qos)

    def _update_collision(self, data, limb):
        self._arm_state['collide'][limb] = len(data.collision_object) > 0
        self._check_arm_state()

    def _check_arm_state(self):
        for limb in self._limbs:
            joint_names = [limb + '_' + j for j in ['s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2']]
            angles = [self._arms[limb].joint_angle(joint) for joint in joint_names]

            untuck_ref = self._joint_moves['untuck'][limb]
            tuck_ref = self._joint_moves['tuck'][limb][0:4]
            at_untuck = [abs(a - b) <= self._untuck_threshold for a, b in zip(angles, untuck_ref)]
            at_tuck = [abs(a - b) <= self._tuck_threshold for a, b in zip(angles[0:4], tuck_ref)]

            if all(at_untuck):
                self._arm_state['tuck'][limb] = 'untuck'
            elif all(at_tuck):
                self._arm_state['tuck'][limb] = 'tuck'
            else:
                self._arm_state['tuck'][limb] = 'none'

            s1 = self._arms[limb].joint_angle(limb + '_s1')
            self._arm_state['flipped'][limb] = s1 <= self._peak_angle

    def _prepare_to_tuck(self):
        self._head = baxter_interface.Head(self._node)
        self._head_centered = False
        if self._rs.state().enabled:
            self._head.set_pan(0.0, 0.5, timeout=0)
            self._head_centered = True

    def _move_to(self, tuck, disabled):
        for limb in self._limbs:
            self._arms[limb].set_joint_position_speed(0.45)
            if disabled[limb]:
                self._disable_pub[limb].publish(Empty())

        cmd = {limb: self._arms[limb].joint_angles() for limb in self._limbs}
        vel = {limb: {j: 0.0 for j in cmd[limb]} for limb in self._limbs}

        def step():
            enabled = self._rs.state().enabled
            if not enabled:
                self._enable_pub.publish(Bool(data=True))
            elif not self._head_centered and self._head is not None:
                self._head.set_pan(0.0, 0.5, timeout=0)
                self._head_centered = True

            for limb in self._limbs:
                if disabled[limb]:
                    self._disable_pub[limb].publish(Empty())
                if limb in tuck:
                    measured = self._arms[limb].joint_angles()
                    if not enabled:
                        cmd[limb] = measured
                        vel[limb] = {j: 0.0 for j in measured}
                        continue
                    joints = ('s0', 's1', 'e0', 'e1', 'w0', 'w1', 'w2')
                    joint_names = [f'{limb}_{j}' for j in joints]
                    target = dict(zip(joint_names, self._joint_moves[tuck[limb]][limb]))
                    step_joint_positions(
                        cmd[limb],
                        vel[limb],
                        target,
                        measured,
                        self._period,
                        max_vel=0.38,
                        max_acc=0.75,
                        max_lead=0.15,
                    )
                    self._arms[limb].set_joint_positions(cmd[limb])

        def goal_reached():
            self._check_arm_state()
            return all(self._arm_state['tuck'][limb] == goal for limb, goal in tuck.items())

        try:
            sync.stream_until(
                self._node,
                test=goal_reached,
                timeout=-1.0,
                rate=1.0 / self._period,
                raise_on_error=False,
                body=step,
            )
        finally:
            for limb in self._limbs:
                self._arms[limb].set_joint_position_speed(0.3)

        should_disable = self._tuck and self._arm_filter is None
        if should_disable and any(self._arm_state['collide'][limb] for limb in self._limbs):
            self._rs.disable(self._node)
        return

    def supervised_tuck(self):
        self._prepare_to_tuck()
        self._check_arm_state()

        if self._tuck:
            if all(self._arm_state['tuck'][limb] == 'tuck' for limb in self._limbs):
                self._node.get_logger().info("Tucking: Arms already in 'Tucked' position.")
                self._done = True
                return
            else:
                self._node.get_logger().info('Tucking: One or more arms not Tucked.')
                any_flipped = not all(self._arm_state['flipped'][limb] for limb in self._limbs)
                if any_flipped:
                    mode = 'on' if any_flipped else 'off'
                    log = self._node.get_logger()
                    log.info(f'Moving to neutral start position with collision {mode}.')

                self._check_arm_state()
                actions = {}
                disabled = {'left': True, 'right': True}
                for limb in self._limbs:
                    if not self._arm_state['flipped'][limb]:
                        actions[limb] = 'untuck'
                        disabled[limb] = False
                self._move_to(actions, disabled)

                self._node.get_logger().info('Tucking: Tucking with collision avoidance off.')
                actions = {limb: 'tuck' for limb in self._limbs}
                disabled = {limb: True for limb in self._limbs}
                self._move_to(actions, disabled)
                self._done = True
                return

        else:
            if any(self._arm_state['flipped'][limb] for limb in self._limbs):
                log = self._node.get_logger()
                log.info('Untucking: disabling collision avoidance while arms untuck.')
                self._check_arm_state()
                suppress = {limb: self._arm_state['flipped'][limb] for limb in self._limbs}
                actions = {limb: 'untuck' for limb in self._limbs}
                self._move_to(actions, suppress)
                self._done = True
                return
            else:
                log = self._node.get_logger()
                log.info('Untucking: Arms already Untucked; Moving to neutral position.')
                self._check_arm_state()
                suppress = {limb: self._arm_state['flipped'][limb] for limb in self._limbs}
                actions = {limb: 'untuck' for limb in self._limbs}
                self._move_to(actions, suppress)
                self._done = True
                return

    def clean_shutdown(self):
        if not self._done:
            self._node.get_logger().warn('Aborting: Shutting down safely...')
        colliding = any(self._arm_state['collide'][limb] for limb in self._limbs)
        should_disable = (self._tuck and self._arm_filter is None) or not self._done
        if should_disable and colliding:
            sync.stream_until(
                self._node,
                test=lambda: not self._rs.state().enabled,
                timeout=3.0,
                rate=1.0 / self._period,
                raise_on_error=False,
                body=lambda: (
                    [pub.publish(Empty()) for pub in self._disable_pub.values()],
                    self._enable_pub.publish(Bool(data=False)),
                ),
            )


def main(args=None):
    parser = argparse.ArgumentParser()
    tuck_group = parser.add_mutually_exclusive_group(required=True)
    tuck_group.add_argument(
        '-t',
        '--tuck',
        dest='tuck',
        nargs='?',
        const='both',
        choices=['left', 'right', 'both'],
        default=None,
        help='tuck arms {left, right, both} (default: both)',
    )
    tuck_group.add_argument(
        '-u',
        '--untuck',
        dest='untuck',
        nargs='?',
        const='both',
        choices=['left', 'right', 'both'],
        default=None,
        help='untuck arms {left, right, both} (default: both)',
    )

    rclpy.init(args=args)
    # Reject unknown flags (e.g. --left) instead of silently moving both arms
    parsed_args = parser.parse_args(remove_ros_args(args)[1:])
    tuck = parsed_args.tuck is not None
    arm = parsed_args.tuck if parsed_args.tuck else parsed_args.untuck

    node = rclpy.create_node('rsdk_tuck_arms')
    node.get_logger().info('Initializing node... ')
    prefix = 'T' if tuck else 'Unt'
    target = 'both arms' if arm == 'both' else f'{arm} arm'
    node.get_logger().info(f'{prefix}ucking {target}')

    tucker = Tuck(node, tuck, None if arm == 'both' else arm)

    try:
        tucker.supervised_tuck()
        node.get_logger().info('Finished tuck')
    except KeyboardInterrupt:
        pass
    finally:
        tucker.clean_shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
