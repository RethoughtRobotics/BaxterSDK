#!/usr/bin/python3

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

import argparse
import sys

import baxter_interface
import rclpy
from rclpy.node import Node
from rclpy.task import Future


class NavigatorIO(object):

    def __init__(self, node: Node):
        self._node = node
        self._navs = (
            baxter_interface.Navigator('left', self._node),
            baxter_interface.Navigator('right', self._node),
            baxter_interface.Navigator('torso_left', self._node),
            baxter_interface.Navigator('torso_right', self._node),
        )

    def blink(self):
        self._node.get_logger().info("Blinking LED's for 10 seconds")
        done = Future()
        ticks = [0]

        def _on_tick():
            for nav in self._navs:
                nav.inner_led = not nav.inner_led
                nav.outer_led = not nav.outer_led
            ticks[0] += 1
            if ticks[0] >= 100 and not done.done():
                done.set_result(None)

        timer = self._node.create_timer(0.1, _on_tick)
        try:
            rclpy.spin_until_future_complete(self._node, done)
        finally:
            self._node.destroy_timer(timer)

    def echo_input(self):
        logger = self._node.get_logger()

        def b0_pressed(v):
            logger.info('Button 0: %s' % (v,))

        def b1_pressed(v):
            logger.info('Button 1: %s' % (v,))

        def b2_pressed(v):
            logger.info('Button 2: %s' % (v,))

        def wheel_moved(v):
            logger.info('Wheel Increment: %d, New Value: %s' % (v, nav.wheel))

        nav = baxter_interface.Navigator('left', self._node)
        nav.button0_changed.connect(b0_pressed)
        nav.button1_changed.connect(b1_pressed)
        nav.button2_changed.connect(b2_pressed)
        nav.wheel_changed.connect(wheel_moved)

        logger.info('Press input buttons on the left navigator, input will be echoed here.')

        done = Future()
        timer = self._node.create_timer(
            10.0, lambda: None if done.done() else done.set_result(None)
        )
        try:
            rclpy.spin_until_future_complete(self._node, done)
        finally:
            self._node.destroy_timer(timer)


def main():
    """
    Demonstrate Navigator LED output and button/wheel input.

    Demonstrates Navigator output by blinking the lights, or
    Navigator input by echoing input values from wheels and
    buttons.

    Run this example, selecting either the input or output action
    with the corresponding arguments, then follow the instructions
    on screen.

    Uses the baxter_interface.Navigator class to interface with the
    four Navigator button/LED controls. Also shows a nice example of
    using the button_changed Signal feature.
    """
    rclpy.init()
    node = rclpy.create_node('rsdk_navigator_io')
    nav_io = NavigatorIO(node)
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt, description=main.__doc__)
    action_grp = parser.add_mutually_exclusive_group(required=True)
    action_grp.add_argument(
        '-b',
        '--blink',
        dest='action',
        action='store_const',
        const=nav_io.blink,
        help='Blink navigator lights for 10 seconds',
    )
    action_grp.add_argument(
        '-i',
        '--input',
        dest='action',
        action='store_const',
        const=nav_io.echo_input,
        help='Show input of left arm for 10 seconds',
    )
    args = parser.parse_args()

    try:
        args.action()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
