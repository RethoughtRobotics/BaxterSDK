"""Each simulated camera publishes the JPEG copy recordings store, as the robot's cameras do: the hand
cameras on image/processed/compressed, the third_eye on its image topic's /compressed."""

import types

import cv2
import numpy as np
from builtin_interfaces.msg import Time

from baxter_mujoco.cameras import Camera


class Publisher:
    def __init__(self, topic, subscribers):
        self.topic, self.subscribers, self.sent = topic, subscribers, []

    def get_subscription_count(self):
        return self.subscribers

    def publish(self, msg):
        self.sent.append(msg)


class Node:
    def __init__(self, subscribed):
        self.pubs, self.subscribed = {}, subscribed

    def create_publisher(self, msg_type, topic, qos):
        self.pubs[topic] = Publisher(topic, 1 if topic in self.subscribed else 0)
        return self.pubs[topic]


def rig(h, w):
    image = np.zeros((h, w, 3), np.uint8)
    image[..., 0] = 255  # pure red, RGB
    return types.SimpleNamespace(render=lambda name: image)


def camera(node, name, topic):
    return Camera(node, name, topic, 'frame', (64, 40), (40.0, 40.0), (32.0, 20.0), 'bgra8', False)


def test_hand_camera_jpeg_on_processed_compressed():
    topic = '/cameras/left_hand_camera/image/processed/compressed'
    node = Node({topic})
    camera(node, 'left_hand', '/cameras/left_hand_camera/image').publish(rig(40, 64), Time(sec=7))
    (msg,) = node.pubs[topic].sent
    assert msg.format == 'bgra8; jpeg compressed bgr8' and msg.header.stamp.sec == 7
    bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
    np.testing.assert_allclose(bgr[20, 32], [0, 0, 255], atol=3)  # still red


def test_third_eye_jpeg_on_its_own_compressed_topic():
    topic = '/cameras/third_eye/color/image_raw/compressed'
    node = Node({topic})
    camera(node, 'third_eye', '/cameras/third_eye/color/image_raw').publish(rig(40, 64), Time(sec=1))
    assert len(node.pubs[topic].sent) == 1


def test_nothing_rendered_without_subscribers():
    node = Node(set())
    rendered = []
    camera(node, 'left_hand', '/cameras/left_hand_camera/image').publish(
        types.SimpleNamespace(render=lambda name: rendered.append(name)), Time()
    )
    assert not rendered
