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

import errno

from baxter_core_msgs.msg import RobustControllerStatus
from baxter_interface import sync
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


class RobustController(object):
    (STATE_IDLE, STATE_STARTING, STATE_RUNNING, STATE_STOPPING) = range(4)

    def __init__(self, node: Node, namespace, enable_msg, disable_msg, timeout=60):
        """
        Wrap control of a RobustController.

        @param namespace: namespace containing the enable and status topics
        @param enable_msg: message to send to enable the RC
        @param disable_msg: message to send to disable the RC
        @param timeout: seconds to wait for the RC to finish [60]
        """
        self._node = node

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._command_pub = self._node.create_publisher(
            type(enable_msg), namespace + '/enable', qos
        )

        self._status_sub = self._node.create_subscription(
            RobustControllerStatus, namespace + '/status', self._callback, qos
        )

        self._enable_msg = enable_msg
        self._disable_msg = disable_msg
        self._timeout = timeout
        self._state = self.STATE_IDLE
        self._return = 0

        rclpy.get_default_context().on_shutdown(self._on_shutdown)

    def _callback(self, msg):
        if self._state == self.STATE_RUNNING:
            if msg.complete == RobustControllerStatus.COMPLETE_W_SUCCESS:
                self._state = self.STATE_STOPPING
                self._return = 0

            elif msg.complete == RobustControllerStatus.COMPLETE_W_FAILURE:
                self._state = self.STATE_STOPPING
                self._return = errno.EIO

            elif not msg.isEnabled:
                self._state = self.STATE_IDLE
                self._return = errno.ENOMSG

        elif self._state == self.STATE_STOPPING and not msg.isEnabled:
            # Would be nice to use msg.state here, but it does not
            # consistently reflect reality.
            self._state = self.STATE_IDLE

        elif self._state == self.STATE_STARTING and msg.isEnabled:
            self._state = self.STATE_RUNNING

    def _run_loop(self):
        # RobustControllers need messages at < 1Hz in order to continue
        # their current operation.
        start = self._node.get_clock().now()

        def step() -> None:
            if (
                self._state == self.STATE_RUNNING
                and (self._node.get_clock().now() - start).nanoseconds / 1e9 > self._timeout
            ):
                self._state = self.STATE_STOPPING
                self._command_pub.publish(self._disable_msg)
                self._return = errno.ETIMEDOUT
            elif self._state in (self.STATE_STARTING, self.STATE_RUNNING):
                self._command_pub.publish(self._enable_msg)
            elif self._state == self.STATE_STOPPING:
                self._command_pub.publish(self._disable_msg)

        sync.stream_until(
            self._node,
            test=lambda: self._state == self.STATE_IDLE,
            timeout=-1.0,
            rate=2.0,
            raise_on_error=False,
            body=step,
        )

    def _on_shutdown(self):
        if self._state != self.STATE_IDLE:
            if rclpy.ok():
                self._command_pub.publish(self._disable_msg)
            self._state = self.STATE_STOPPING
            self._return = errno.ECONNABORTED

    def run(self):
        """Enable the RobustController and run until completion or error."""
        self._state = self.STATE_STARTING
        self._command_pub.publish(self._enable_msg)
        self._run_loop()
        if self._return != 0:
            msgs = {
                errno.EIO: 'Robust controller failed',
                errno.ENOMSG: 'Robust controller failed to enable',
                errno.ETIMEDOUT: 'Robust controller timed out',
                errno.ECONNABORTED: 'Robust controller interrupted by user',
            }

            msg = msgs.get(self._return, None)
            if msg:
                raise IOError(self._return, msg)
            raise IOError(self._return)
