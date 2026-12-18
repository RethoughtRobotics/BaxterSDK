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

"""Baxter RSDK Head Action Server."""

from math import fabs
import threading

from baxter_core_msgs.msg import HeadPanCommand
import baxter_interface
from baxter_interface import settings, sync
from control_msgs.action import SingleJointPosition
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node


class HeadActionServer(object):

    def __init__(self, node: Node):
        self._node = node
        self._param_lock = threading.Lock()
        self._goal_seq = 0
        self._dyn = self._load_params(node)
        self._ns = 'robot/head/head_action'
        self._action_name = self._node.get_name()
        self._head = baxter_interface.Head(node=self._node)
        self._prm = {'dead_zone': settings.HEAD_PAN_ANGLE_TOLERANCE}
        self._timeout = 5.0
        self._cb_group = ReentrantCallbackGroup()

        # Register callbacks/servers only after all state accessed by them is initialized.
        node.add_on_set_parameters_callback(self._on_set_parameters)
        self._server = ActionServer(
            self._node,
            SingleJointPosition,
            self._ns,
            execute_callback=self._on_head_action,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )

    def _on_set_parameters(self, params):
        with self._param_lock:
            for param in params:
                if param.name in self._dyn:
                    self._dyn[param.name] = param.value
        return SetParametersResult(successful=True)

    @staticmethod
    def _load_params(node):
        def _param(name, default, desc):
            if node.has_parameter(name):
                return node.get_parameter(name).value
            return node.declare_parameter(name, default, desc).value

        params = {}
        params['head_timeout'] = _param(
            'head_timeout',
            5.0,
            ParameterDescriptor(
                description='Head action timeout in seconds (<0 disables timeout)',
                floating_point_range=[
                    FloatingPointRange(from_value=-1.0, to_value=120.0, step=0.0)
                ],
            ),
        )
        params['head_goal'] = _param(
            'head_goal',
            settings.HEAD_PAN_ANGLE_TOLERANCE,
            ParameterDescriptor(
                description='Head pan goal tolerance in radians',
                floating_point_range=[
                    FloatingPointRange(from_value=0.001, to_value=1.0, step=0.0)
                ],
            ),
        )
        return params

    def _get_head_parameters(self):
        with self._param_lock:
            self._timeout = self._dyn['head_timeout']
            self._prm['dead_zone'] = self._dyn['head_goal']

    def _update_feedback(self, goal_handle):
        fdbk = SingleJointPosition.Feedback()
        fdbk.position = self._head.pan()
        goal_handle.publish_feedback(fdbk)

    def _command_head(self, position, speed):
        self._head.set_pan(position, speed, timeout=0)

    def _check_state(self, position):
        return fabs(self._head.pan() - position) < self._prm['dead_zone']

    async def _on_head_action(self, goal_handle):
        self._goal_seq += 1
        seq = self._goal_seq
        result = SingleJointPosition.Result()
        goal = goal_handle.request
        position = goal.position
        velocity = goal.max_velocity
        if velocity < HeadPanCommand.MIN_SPEED_RATIO:
            velocity = HeadPanCommand.MAX_SPEED_RATIO

        self._get_head_parameters()
        self._update_feedback(goal_handle)

        period = 1.0 / 20.0
        start_time = self._node.get_clock().now().nanoseconds * 1e-9

        def step() -> bool:
            if seq != self._goal_seq or not rclpy.ok():
                if goal_handle.is_active:
                    goal_handle.abort()
                return False
            if goal_handle.is_cancel_requested:
                self._node.get_logger().info(
                    '%s: Head Action Preempted' % (self._action_name,)
                )
                goal_handle.canceled()
                return False
            self._update_feedback(goal_handle)
            if self._check_state(position):
                goal_handle.succeed()
                return False
            elapsed = self._node.get_clock().now().nanoseconds * 1e-9 - start_time
            if self._timeout >= 0.0 and elapsed >= self._timeout:
                self._node.get_logger().error(
                    '%s: Head Command Not Achieved in Allotted Time' % (self._action_name,)
                )
                goal_handle.abort()
                return False
            self._command_head(position, velocity)
            return True

        await sync.run_timer(self._node, period, step, self._cb_group)
        if goal_handle.is_active and rclpy.ok():
            self._update_feedback(goal_handle)
            goal_handle.abort()
        return result
