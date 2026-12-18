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

from baxter_core_msgs.msg import (
    AnalogIOState,
    AnalogOutputCommand,
)
from baxter_interface import sync
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


class AnalogIO(object):
    """
    Interface class for a simple Analog Input/Output on the Baxter robot.

    Input
      - read input state
    Output
      - set new output state
      - read current output state
    """

    def __init__(self, node: Node, component_id: str):
        """
        Initialize an AnalogIO component interface.

        @param component_id: unique id of analog component
        """
        self._node = node
        self._id = component_id
        self._component_type = 'analog_io'
        self._is_output = False

        self._state: dict[str, int] = {}
        self._ready = sync.ReadyFlag()

        type_ns = '/robot/' + self._component_type
        topic_base = type_ns + '/' + self._id

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._sub_state = self._node.create_subscription(
            AnalogIOState, topic_base + '/state', self._on_io_state, qos
        )

        sync.wait_ready(
            node,
            self._ready,
            timeout=2.0,
            timeout_msg=f'Failed to get current analog_io state from {topic_base}',
        )

        # check if output-capable before creating publisher
        if self._is_output:
            self._pub_output = self._node.create_publisher(
                AnalogOutputCommand, type_ns + '/command', qos
            )

    def _on_io_state(self, msg):
        """Update the internally stored state of the Analog Input/Output."""
        self._is_output = not msg.is_input_only
        self._state['value'] = msg.value
        self._ready.trigger()

    def state(self):
        """Return the latest value of the Analog Input/Output."""
        return self._state['value']

    def is_output(self):
        """Check if IO is capable of output."""
        return self._is_output

    def set_output(self, value, timeout=2.0):
        """
        Control the state of the Analog Output.

        @type value: uint16
        @param value: new state of the Output.
        @type timeout: float
        @param timeout: Seconds to wait for the io to reflect command.
                        If 0, just command once and return. [0]
        """
        if not self._is_output:
            raise IOError(
                errno.EACCES,
                f'Component is not an output [{self._component_type}: {self._id}]',
            )
        cmd = AnalogOutputCommand()
        cmd.name = self._id
        cmd.value = value
        self._pub_output.publish(cmd)

        if not timeout == 0:
            sync.stream_until(
                self._node,
                test=lambda: self.state() == value,
                timeout=timeout,
                rate=100,
                timeout_msg=(f'Failed to command analog io to: {(value,)}'),
                body=lambda: self._pub_output.publish(cmd),
            )
