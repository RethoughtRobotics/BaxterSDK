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
from baxter_maintenance_msgs.msg import CalibrateArmEnable
import rclpy
from rclpy.node import Node


class CalibrateArm(baxter_interface.RobustController):

    def __init__(self, node: Node, limb):
        """
        Wrap the CalibrateArm RobustController.

        @param limb: Limb to run CalibrateArm on [left/right]
        """
        enable_msg = CalibrateArmEnable(isEnabled=True, uid='sdk')

        disable_msg = CalibrateArmEnable(isEnabled=False, uid='sdk')

        # Initialize RobustController, use 10 minute timeout for the
        # CalibrateArm process
        super(CalibrateArm, self).__init__(
            node, f'robustcontroller/{limb}/CalibrateArm', enable_msg, disable_msg, 10 * 60
        )


def gripper_removed(node, side):
    """Verify grippers are removed for calibration/tare."""
    gripper = baxter_interface.Gripper(side, node=node)
    if gripper.type() != 'custom':
        node.get_logger().error(
            'Cannot calibrate with grippers attached. Remove grippers before calibration!'
        )
        return False
    return True


def main():
    parser = argparse.ArgumentParser()
    required = parser.add_argument_group('required arguments')
    required.add_argument(
        '-l',
        '--limb',
        required=True,
        choices=['left', 'right'],
        help='Calibrate the specified arm',
    )
    args = parser.parse_args()
    arm = args.limb

    rclpy.init()
    node = Node(f'rsdk_calibrate_arm_{arm}')

    try:
        node.get_logger().info('Preparing to calibrate...')
        node.get_logger().warn(
            'IMPORTANT: Make sure to remove grippers and other attachments '
            'before running calibrate.'
        )
        if not gripper_removed(node, arm):
            return 1

        rs = baxter_interface.RobotEnable(node)
        rs.enable(node)
        cat = CalibrateArm(node, arm)
        node.get_logger().info(f'Running calibrate on {arm} arm')

        error = None
        try:
            cat.run()
        except Exception as e:
            error = str(e)
        finally:
            try:
                rs.disable(node)
            except Exception:
                pass

        if error is None:
            node.get_logger().info('Calibrate arm finished')
        else:
            node.get_logger().error(f'Calibrate arm failed: {error}')

        return 0 if error is None else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
