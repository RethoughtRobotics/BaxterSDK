#!/usr/bin/env python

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
import time

import baxter_interface as baxter
import rclpy
from rclpy.node import Node


def test_interface(node: Node, io_component='torso_fan'):
    """Ramp an Analog component from 0 to 100, then back down to 0."""
    logger = node.get_logger()
    logger.info(f'Ramping output of Analog IO component: {io_component}')

    b = baxter.AnalogIO(node, io_component)

    # start: 0.0
    logger.info(str(b.state()))

    # ramp up
    for i in range(0, 101, 10):
        b.set_output(i)
        logger.info(str(i))
        time.sleep(0.5)
    # max: 100.0
    logger.info(str(b.state()))

    # ramp down
    for i in range(100, -1, -10):
        b.set_output(i)
        logger.info(str(i))
        time.sleep(0.5)
    # (fans off)
    b.set_output(0)


def main():
    """
    Ramp Analog IO output up and down.

    Demonstrates the use of baxter_interface.AnalogIO.
    Run this example and listen to the fan as output changes.
    """
    epilog = """
ROS Parameters:
  component_id        - name of AnalogIO component to use

Baxter AnalogIO
    Note that 'AnalogIO' components are only those that use
    the custom ROS Messages baxter_core_msgs/AnalogIOState
    and baxter_core_msgs/AnalogOutputCommand.

    AnalogIO component names can be found on the Wiki or by
    echoing the names field of the analog_io_states topic:
      $ ros2 topic echo /robot/analog_io_states/names --once
    """
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(
        formatter_class=arg_fmt, description=main.__doc__, epilog=epilog
    )
    parser.add_argument(
        '-c',
        '--component',
        dest='component_id',
        default='torso_fan',
        help='name of Analog IO component to use (default:= torso_fan)',
    )
    args = parser.parse_args()

    with rclpy.init(args=sys.argv):
        node = rclpy.create_node('rsdk_analog_io_rampup')

        node.declare_parameter('component_id', args.component_id)
        io_component = node.get_parameter('component_id').get_parameter_value().string_value
        test_interface(node, io_component)


if __name__ == '__main__':
    main()
