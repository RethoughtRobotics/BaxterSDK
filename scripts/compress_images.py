#!/usr/bin/env python3
"""JPEG copies of camera topics on <topic>/compressed (sensor_msgs/CompressedImage), for rollout
recordings: raw images are ~3 GB a minute. Stands in for image_transport's compressed plugin,
which is not installed (apt: ros-${ROS_DISTRO}-image-transport-plugins).
A copy is published only when no one else supplies <topic>/compressed: a camera driver (the ZED publishes its
own, JPEG quality 95) always wins, and between this and the RethoughtAI recorder's compressor the one already
publishing keeps on. Two copies of each frame doubled every bag and the inpainting node's input.
Usage: compress_images.py TOPIC [TOPIC ...]   (Ctrl+C stops)"""

import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

QUALITY = 90
CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}
GRACE_S, RECHECK_S = 1.0, 2.0  # discovery settles after start; a driver started later is noticed within RECHECK_S
COMPRESSORS = ('rai_recorder_compression', 'compress_images')


def should_publish(publisher_nodes, own_node, publishing):
    """Whether to publish, given the node names publishing the compressed topic."""
    others = [name for name in publisher_nodes if name != own_node]
    if any(name not in COMPRESSORS for name in others):
        return False  # a camera driver publishes it
    return publishing or not others


def main():
    rclpy.init()
    node = rclpy.create_node('compress_images')
    started = time.monotonic()
    for topic in sys.argv[1:]:
        state = {'pub': None, 'checked': float('-inf')}

        def on_image(msg, state=state, out=topic + '/compressed'):
            now = time.monotonic()
            if now - started < GRACE_S:
                return
            if now - state['checked'] >= RECHECK_S:
                state['checked'] = now
                nodes = [info.node_name for info in node.get_publishers_info_by_topic(out)]
                publish = should_publish(nodes, node.get_name(), state['pub'] is not None)
                if not publish and state['pub'] is not None:
                    node.destroy_publisher(state['pub'])
                    state['pub'] = None
                elif publish and state['pub'] is None:
                    state['pub'] = node.create_publisher(CompressedImage, out, 10)
            if state['pub'] is None:
                return
            a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, CHANNELS[msg.encoding])[..., :3]
            bgr = a if msg.encoding.startswith('bgr') else a[..., ::-1]
            ok, jpeg = cv2.imencode('.jpg', np.ascontiguousarray(bgr), [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
            if ok:
                state['pub'].publish(
                    CompressedImage(header=msg.header, format='bgr8; jpeg compressed bgr8', data=jpeg.tobytes())
                )

        node.create_subscription(Image, topic, on_image, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except Exception:  # Ctrl+C: rclpy shuts the context down under spin
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
