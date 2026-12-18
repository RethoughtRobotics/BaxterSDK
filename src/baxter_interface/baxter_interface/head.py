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


import threading

from typing import Any

from baxter_core_msgs.msg import (
    HeadPanCommand,
    HeadState,
)
from baxter_interface import settings, sync
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class Head(object):
    """
    Interface class for the head on the Baxter Robot.

    Used to control the head pan angle and to enable/disable the head nod
    action.
    """

    def __init__(self, node: Node):
        """Initialize the head interface."""
        self._state: dict[str, Any] = {}
        self._state_lock = threading.Lock()
        self._ready = sync.ReadyFlag()
        self._node = node

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._pub_pan = self._node.create_publisher(
            HeadPanCommand, '/robot/head/command_head_pan', qos
        )

        self._pub_nod = self._node.create_publisher(
            Bool, '/robot/head/command_head_nod', qos
        )

        state_topic = '/robot/head/head_state'
        self._sub_state = self._node.create_subscription(
            HeadState, state_topic, self._on_head_state, qos
        )

        sync.wait_ready(
            self._node,
            self._ready,
            timeout=5.0,
            timeout_msg=(f'Failed to get current head state from {state_topic}'),
        )

    def _on_head_state(self, msg):
        with self._state_lock:
            self._state['pan'] = msg.pan
            self._state['panning'] = msg.is_turning
            self._state['nodding'] = msg.is_nodding
        self._ready.trigger()

    def pan(self):
        """
        Get the current pan angle of the head.

        @rtype: float
        @return: current angle in radians
        """
        with self._state_lock:
            return self._state['pan']

    def nodding(self):
        """
        Check if the head is currently nodding.

        @rtype: bool
        @return: True if the head is currently nodding, False otherwise.
        """
        with self._state_lock:
            return self._state['nodding']

    def panning(self):
        """
        Check if the head is currently panning.

        @rtype: bool
        @return: True if the head is currently panning, False otherwise.
        """
        with self._state_lock:
            return self._state['panning']

    def set_pan(self, angle, speed=1.0, timeout=10.0, scale_speed=False):
        """
        Pan at the given speed to the desired angle.

        @type angle: float
        @param angle: Desired pan angle in radians.
        @type speed: int
        @param speed: Desired speed to pan at, range is 0-1.0 [1.0]
        @type timeout: float
        @param timeout: Seconds to wait for the head to pan to the
                        specified angle. If 0, just command once and
                        return. [10]
        @param scale_speed: Scale speed to pan at by a factor of 100,
                            to use legacy range between 0-100 [100]
        """
        if scale_speed:
            cmd_speed = speed / 100.0
        else:
            cmd_speed = speed
        if (
            cmd_speed < HeadPanCommand.MIN_SPEED_RATIO
            or cmd_speed > HeadPanCommand.MAX_SPEED_RATIO
        ):
            self._node.get_logger().error(
                ('Commanded Speed, ({0}), outside of valid range [{1}, {2}]').format(
                    cmd_speed, HeadPanCommand.MIN_SPEED_RATIO, HeadPanCommand.MAX_SPEED_RATIO
                )
            )
        msg = HeadPanCommand(target=angle, speed_ratio=cmd_speed, enable_pan_request=True)
        self._pub_pan.publish(msg)

        if not timeout == 0:
            sync.stream_until(
                self._node,
                lambda: abs(self.pan() - angle) <= settings.HEAD_PAN_ANGLE_TOLERANCE,
                timeout=timeout,
                rate=100,
                timeout_msg=f'Failed to move head to pan command {angle}',
                body=lambda: self._pub_pan.publish(msg),
            )

    def command_nod(self, timeout=5.0):
        """
        Command the head to nod once.

        @type timeout: float
        @param timeout: Seconds to wait for the head to nod.
                        If 0, just command once and return. [0]
        """
        self._pub_nod.publish(Bool(data=True))

        if not timeout == 0:
            # Wait for nod to initiate
            sync.stream_until(
                self._node,
                test=self.nodding,
                timeout=timeout,
                rate=100,
                timeout_msg='Failed to initiate head nod command',
                body=lambda: self._pub_nod.publish(Bool(data=True)),
            )

            # Wait for nod to complete
            sync.stream_until(
                self._node,
                test=lambda: not self.nodding(),
                timeout=timeout,
                rate=100,
                timeout_msg='Failed to complete head nod command',
                body=lambda: self._pub_nod.publish(Bool(data=False)),
            )
