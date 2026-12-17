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
import os
import random
import sys
import time

import cv2
import cv_bridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import (
    Image,
)


def send_image(path, node: Node):
    """
    Send the image at the specified path to Baxter's head display.

    @param path: path to the image file to load and send
    """
    qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
    img = cv2.imread(path)
    msg = cv_bridge.CvBridge().cv2_to_imgmsg(img, encoding='bgr8')
    pub = node.create_publisher(Image, '/robot/xdisplay', qos)
    deadline = time.monotonic() + 1.5
    while rclpy.ok() and pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.1)


def send_gif(path, node: Node):
    """
    Send the gif at the specified path to Baxter's head display.

    @param path: path to the gif file to load and send
    """
    qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
    cap = cv2.VideoCapture(path)
    pub = node.create_publisher(Image, '/robot/xdisplay', qos)

    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            random_delay = random.randint(2, 5)
            time.sleep(random_delay)
            continue

        frame = cv2.resize(frame, (1024, 600))
        msg = cv_bridge.CvBridge().cv2_to_imgmsg(frame, encoding='bgr8')
        pub.publish(msg)
        time.sleep(0.03)


def main():
    """
    Display a given image file on Baxter's face.

    Pass the relative or absolute file path to an image file on your
    computer, and the example will read and convert the image using
    cv_bridge, sending it to the screen as a standard ROS Image Message.
    """
    epilog = """
Notes:
    Max screen resolution is 1024x600.
    Images are always aligned to the top-left corner.
    Image formats are those supported by OpenCv - LoadImage().
    """
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(
        formatter_class=arg_fmt, description=main.__doc__, epilog=epilog
    )
    required = parser.add_argument_group('required arguments')
    required.add_argument(
        '-f', '--file', metavar='PATH', required=True, help='Path to image file to send'
    )
    parser.add_argument(
        '-d',
        '--delay',
        metavar='SEC',
        type=float,
        default=0.0,
        help='Time in seconds to wait before publishing image',
    )
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('rsdk_xdisplay_image')

    if not os.access(args.file, os.R_OK):
        node.get_logger().error(f'Cannot read file at {args.file}')
        return 1

    # Wait for specified time
    if args.delay > 0:
        node.get_logger().info(
            f'Waiting for {args.delay} second(s) before publishing image to face'
        )
        time.sleep(args.delay)

    if args.file.lower().endswith('.gif'):
        send_gif(args.file, node=node)
    else:
        send_image(args.file, node=node)
    return 0


if __name__ == '__main__':
    sys.exit(main())
