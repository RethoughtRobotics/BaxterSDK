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

import collections
import copy
import math
import threading

from baxter_core_msgs.msg import (
    EndpointState,
    JointCommand,
)
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from baxter_interface import settings, sync  # noqa: I100
from baxter_interface.speed_gate import SpeedGate


def step_joint_positions(
    cmd,
    vel,
    targets,
    measured,
    dt,
    max_vel=0.35,
    max_acc=0.8,
    max_lead=0.15,
):
    """Advance `cmd` and `vel` synchronously along the joint-space line toward `targets`."""
    errs = {j: targets[j] - cmd[j] for j in targets if j in cmd}
    max_err = max((abs(e) for e in errs.values()), default=0.0)
    if max_err <= 1e-9:
        for j in errs:
            cmd[j] = targets[j]
            vel[j] = 0.0
        return cmd

    unit = {j: e / max_err for j, e in errs.items()}
    u_norm2 = sum(u * u for u in unit.values())
    v_cur = sum(vel.get(j, 0.0) * u for j, u in unit.items()) / u_norm2
    v_des = min(max_vel, math.sqrt(2.0 * max_acc * max_err))
    dv = max(-max_acc * dt, min(max_acc * dt, v_des - v_cur))
    ds = min(max_err, max(0.0, (v_cur + dv) * dt))

    if max_lead > 0.0:
        for j, u in unit.items():
            if j not in measured or abs(u) <= 1e-9:
                continue
            bound = measured[j] + (max_lead if u > 0.0 else -max_lead)
            ds = min(ds, max(0.0, (bound - cmd[j]) / u))

    for j, u in unit.items():
        prev = cmd[j]
        next_pos = targets[j] if ds >= max_err - 1e-9 else prev + ds * u
        cmd[j] = next_pos
        vel[j] = 0.0 if dt <= 0.0 else (next_pos - prev) / dt
    return cmd


class Limb(object):
    """Interface class for a limb on the Baxter robot."""

    # Containers
    Point = collections.namedtuple('Point', ['x', 'y', 'z'])
    Quaternion = collections.namedtuple('Quaternion', ['x', 'y', 'z', 'w'])

    def __init__(self, limb, node: Node):
        """
        Initialize a Limb controller interface.

        @type limb: str
        @param limb: limb to interface
        """
        self._node = node
        self.name = limb
        self._state_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._joints_ready = sync.ReadyFlag()
        self._endpoint_ready = sync.ReadyFlag()
        self._joint_angle: dict[str, float] = {}
        self._joint_velocity: dict[str, float] = {}
        self._joint_effort: dict[str, float] = {}
        self._cartesian_pose: dict[str, object] = {}
        self._cartesian_velocity: dict[str, object] = {}
        self._cartesian_effort: dict[str, object] = {}

        self._joint_names = {
            'left': [
                'left_s0',
                'left_s1',
                'left_e0',
                'left_e1',
                'left_w0',
                'left_w1',
                'left_w2',
            ],
            'right': [
                'right_s0',
                'right_s1',
                'right_e0',
                'right_e1',
                'right_w0',
                'right_w1',
                'right_w2',
            ],
        }

        latch_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        joint_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Joint commands: match the bridge's SensorDataQoS subscriber (BEST_EFFORT).
        # The bridge's create_bridge_from_2_to_1 uses rclcpp::SensorDataQoS
        # which is BEST_EFFORT + VOLATILE.  With rmw_zenoh_cpp both sides must
        # agree on reliability for messages to actually flow.
        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._state_cb_group = MutuallyExclusiveCallbackGroup()

        ns = '/robot/limb/' + limb + '/'

        self._command_msg = JointCommand()
        self._gate = SpeedGate.of(limb)  # every position/velocity command passes it
        self._gate.measured = self.joint_angles

        self._pub_speed_ratio = node.create_publisher(
            Float64,
            ns + 'set_speed_ratio',
            latch_qos,
        )

        self._pub_joint_cmd = node.create_publisher(
            JointCommand,
            ns + 'joint_command',
            cmd_qos,
        )

        self._pub_joint_cmd_timeout = node.create_publisher(
            Float64,
            ns + 'joint_command_timeout',
            latch_qos,
        )

        self._cartesian_state_sub = node.create_subscription(
            EndpointState,
            ns + 'endpoint_state',
            self._on_endpoint_states,
            joint_qos,
            callback_group=self._state_cb_group,
        )

        joint_state_topic = '/robot/joint_states'
        self._joint_state_sub = node.create_subscription(
            JointState,
            joint_state_topic,
            self._on_joint_states,
            joint_qos,
            callback_group=self._state_cb_group,
        )

        err_msg = ('%s limb init failed to get current joint_states from %s') % (
            self.name.capitalize(),
            joint_state_topic,
        )
        sync.wait_ready(node, self._joints_ready, timeout=1.0, timeout_msg=err_msg)
        err_msg = ('%s limb init failed to get current endpoint_state from %s') % (
            self.name.capitalize(),
            ns + 'endpoint_state',
        )
        sync.wait_ready(node, self._endpoint_ready, timeout=1.0, timeout_msg=err_msg)

    def _on_joint_states(self, msg):
        with self._state_lock:
            for idx, name in enumerate(msg.name):
                if name in self._joint_names[self.name]:
                    self._joint_angle[name] = msg.position[idx]
                    self._joint_velocity[name] = msg.velocity[idx]
                    self._joint_effort[name] = msg.effort[idx]
            ready = len(self._joint_angle) > 0
        if ready:
            self._joints_ready.trigger()

    def _on_endpoint_states(self, msg):
        # Comments in this private method are for documentation purposes.
        # _pose = {'position': (x, y, z), 'orientation': (x, y, z, w)}
        pose = {
            'position': self.Point(
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
            ),
            'orientation': self.Quaternion(
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ),
        }
        # _twist = {'linear': (x, y, z), 'angular': (x, y, z)}
        velocity = {
            'linear': self.Point(
                msg.twist.linear.x,
                msg.twist.linear.y,
                msg.twist.linear.z,
            ),
            'angular': self.Point(
                msg.twist.angular.x,
                msg.twist.angular.y,
                msg.twist.angular.z,
            ),
        }
        # _wrench = {'force': (x, y, z), 'torque': (x, y, z)}
        effort = {
            'force': self.Point(
                msg.wrench.force.x,
                msg.wrench.force.y,
                msg.wrench.force.z,
            ),
            'torque': self.Point(
                msg.wrench.torque.x,
                msg.wrench.torque.y,
                msg.wrench.torque.z,
            ),
        }
        with self._state_lock:
            self._cartesian_pose = pose
            self._cartesian_velocity = velocity
            self._cartesian_effort = effort
        self._endpoint_ready.trigger()

    def joint_names(self):
        """
        Return the names of the joints for the specified limb.

        @rtype: [str]
        @return: ordered list of joint names from proximal to distal
        (i.e. shoulder to wrist).
        """
        return self._joint_names[self.name]

    def joint_angle(self, joint):
        """
        Return the requested joint angle.

        @type joint: str
        @param joint: name of a joint
        @rtype: float
        @return: angle in radians of individual joint
        """
        with self._state_lock:
            return self._joint_angle[joint]

    def joint_angles(self):
        """
        Return all joint angles.

        @rtype: dict({str:float})
        @return: unordered dict of joint name Keys to angle (rad) Values
        """
        with self._state_lock:
            return dict(self._joint_angle)

    def joint_velocity(self, joint):
        """
        Return the requested joint velocity.

        @type joint: str
        @param joint: name of a joint
        @rtype: float
        @return: velocity in radians/s of individual joint
        """
        with self._state_lock:
            return self._joint_velocity[joint]

    def joint_velocities(self):
        """
        Return all joint velocities.

        @rtype: dict({str:float})
        @return: unordered dict of joint name Keys to velocity (rad/s) Values
        """
        with self._state_lock:
            return dict(self._joint_velocity)

    def joint_effort(self, joint):
        """
        Return the requested joint effort.

        @type joint: str
        @param joint: name of a joint
        @rtype: float
        @return: effort in Nm of individual joint
        """
        with self._state_lock:
            return self._joint_effort[joint]

    def joint_efforts(self):
        """
        Return all joint efforts.

        @rtype: dict({str:float})
        @return: unordered dict of joint name Keys to effort (Nm) Values
        """
        with self._state_lock:
            return dict(self._joint_effort)

    def endpoint_pose(self):
        """
        Return Cartesian endpoint pose {position, orientation}.

        @rtype: dict({str:L{Limb.Point},str:L{Limb.Quaternion}})
        @return: position and orientation as named tuples in a dict

        C{pose = {'position': (x, y, z), 'orientation': (x, y, z, w)}}

          - 'position': Cartesian coordinates x,y,z in
                        namedtuple L{Limb.Point}
          - 'orientation': quaternion x,y,z,w in named tuple
                           L{Limb.Quaternion}
        """
        with self._state_lock:
            return copy.deepcopy(self._cartesian_pose)

    def endpoint_velocity(self):
        """
        Return Cartesian endpoint twist {linear, angular}.

        @rtype: dict({str:L{Limb.Point},str:L{Limb.Point}})
        @return: linear and angular velocities as named tuples in a dict

        C{twist = {'linear': (x, y, z), 'angular': (x, y, z)}}

          - 'linear': Cartesian velocity in x,y,z directions in
                      namedtuple L{Limb.Point}
          - 'angular': Angular velocity around x,y,z axes in named tuple
                       L{Limb.Point}
        """
        with self._state_lock:
            return copy.deepcopy(self._cartesian_velocity)

    def endpoint_effort(self):
        """
        Return Cartesian endpoint wrench {force, torque}.

        @rtype: dict({str:L{Limb.Point},str:L{Limb.Point}})
        @return: force and torque at endpoint as named tuples in a dict

        C{wrench = {'force': (x, y, z), 'torque': (x, y, z)}}

          - 'force': Cartesian force on x,y,z axes in
                     namedtuple L{Limb.Point}
          - 'torque': Torque around x,y,z axes in named tuple
                      L{Limb.Point}
        """
        with self._state_lock:
            return copy.deepcopy(self._cartesian_effort)

    def set_command_timeout(self, timeout):
        """
        Set the timeout in seconds for the joint controller.

        @type timeout: float
        @param timeout: timeout in seconds
        """
        self._pub_joint_cmd_timeout.publish(Float64(data=timeout))

    def exit_control_mode(self, timeout=0.2):
        """
        Clean exit from advanced control modes (joint torque or velocity).

        Resets control to joint position mode with current positions.

        @type timeout: float
        @param timeout: control timeout in seconds [0.2]
        """
        self.set_command_timeout(timeout)
        self.set_joint_positions(self.joint_angles())

    def set_joint_position_speed(self, speed):
        """
        Set ratio of max joint speed to use during joint position moves.

        Set the proportion of maximum controllable velocity to use
        during joint position control execution. The default ratio
        is `0.3`, and can be set anywhere from [0.0-1.0] (clipped).
        Once set, a speed ratio will persist until a new execution
        speed is set.

        @type speed: float
        @param speed: ratio of maximum joint speed for execution
                      default= 0.3; range= [0.0-1.0]
        """
        self._pub_speed_ratio.publish(Float64(data=speed))

    def set_joint_positions(self, positions, raw=False):
        """
        Commands the joints of this limb to the specified positions.

        B{IMPORTANT:} 'raw' joint position control mode allows for commanding
        joint positions, without modification, directly to the JCBs
        (Joint Controller Boards). While this results in more unaffected
        motions, 'raw' joint position control mode bypasses the safety system
        modifications (e.g. collision avoidance).
        Please use with caution.

        @type positions: dict({str:float})
        @param positions: joint_name:angle command
        @type raw: bool
        @param raw: advanced, direct position control mode
        """
        names = list(positions.keys())
        command = self._gate.positions(names, list(positions.values()))[0].tolist()
        mode = JointCommand.RAW_POSITION_MODE if raw else JointCommand.POSITION_MODE
        with self._cmd_lock:
            self._command_msg.names = names
            self._command_msg.command = command
            self._command_msg.mode = mode
            self._pub_joint_cmd.publish(self._command_msg)

    def set_joint_velocities(self, velocities):
        """
        Commands the joints of this limb to the specified velocities.

        B{IMPORTANT}: set_joint_velocities must be commanded at a rate great
        than the timeout specified by set_command_timeout. If the timeout is
        exceeded before a new set_joint_velocities command is received, the
        controller will switch modes back to position mode for safety purposes.

        @type velocities: dict({str:float})
        @param velocities: joint_name:velocity command
        """
        names = list(velocities.keys())
        command = self._gate.velocities(names, list(velocities.values())).tolist()
        with self._cmd_lock:
            self._command_msg.names = names
            self._command_msg.command = command
            self._command_msg.mode = JointCommand.VELOCITY_MODE
            self._pub_joint_cmd.publish(self._command_msg)

    def set_joint_torques(self, torques):
        """
        Commands the joints of this limb to the specified torques.

        B{IMPORTANT}: set_joint_torques must be commanded at a rate great than
        the timeout specified by set_command_timeout. If the timeout is
        exceeded before a new set_joint_torques command is received, the
        controller will switch modes back to position mode for safety purposes.

        @type torques: dict({str:float})
        @param torques: joint_name:torque command
        """
        names = list(torques.keys())
        command = list(torques.values())
        with self._cmd_lock:
            self._command_msg.names = names
            self._command_msg.command = command
            self._command_msg.mode = JointCommand.TORQUE_MODE
            self._pub_joint_cmd.publish(self._command_msg)

    def move_to_neutral(self, timeout=15.0):
        """
        Command the joints to the center of their joint ranges.

        Neutral is defined as::
          ['*_s0', '*_s1', '*_e0', '*_e1', '*_w0', '*_w1', '*_w2']
          [0.0, -0.55, 0.0, 0.75, 0.0, 1.26, 0.0]

        @type timeout: float
        @param timeout: seconds to wait for move to finish [15]
        """
        angles = dict(zip(self.joint_names(), [0.0, -0.55, 0.0, 0.75, 0.0, 1.26, 0.0]))
        return self.move_to_joint_positions(angles, timeout)

    def move_to_joint_positions(
        self,
        positions,
        timeout=15.0,
        threshold=settings.JOINT_ANGLE_TOLERANCE,
        test=None,
    ):
        """
        Command the limb to the provided positions (blocking).

        Waits until the reported joint state matches that specified.

        This function uses a low-pass filter to smooth the movement.

        @type positions: dict({str:float})
        @param positions: joint_name:angle command
        @type timeout: float
        @param timeout: seconds to wait for move to finish [15]
        @type threshold: float
        @param threshold: position threshold in radians across each joint when
        move is considered successful [0.008726646]
        @param test: optional function returning True if motion must be aborted
        @return: True if positions reached (or test aborted), False on timeout
        """
        cmd = self.joint_angles()
        vel = {j: 0.0 for j in cmd}
        dt = 0.01

        def ramped_cmd():
            return step_joint_positions(cmd, vel, positions, self.joint_angles(), dt)

        def genf(joint, angle):
            def joint_diff():
                return abs(angle - self.joint_angle(joint))

            return joint_diff

        diffs = [genf(j, a) for j, a in positions.items() if j in cmd]
        timeout_msg = f'{self.name.capitalize()} limb failed to reach commanded joint positions'
        self.set_joint_positions(ramped_cmd())
        return sync.stream_until(
            self._node,
            test=lambda: (callable(test) and test() or all(diff() < threshold for diff in diffs)),  # noqa: E501
            timeout=timeout,
            timeout_msg=timeout_msg,
            rate=100,
            raise_on_error=False,
            body=lambda: self.set_joint_positions(ramped_cmd()),
        )
