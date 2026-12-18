"""Unit tests for the baxter_interface.cameras lifecycle node."""

import threading
import time
import unittest

from baxter_interface.cameras import CamerasNode
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from sensor_msgs.msg import CompressedImage, Image


class TestCamerasLifecycle(unittest.TestCase):
    """Exercise CamerasNode lifecycle transitions and image republishing."""

    @classmethod
    def setUpClass(cls) -> None:
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def test_lifecycle_configure_activate_deactivate_cleanup(self) -> None:
        node = CamerasNode()
        tester = rclpy.create_node('test_cameras_client')
        pub = tester.create_publisher(Image, '/cameras/left_hand_camera/image', 1)
        got: list[Image] = []
        got_jpg: list[CompressedImage] = []
        tester.create_subscription(
            Image, '/cameras/left_hand_camera/image/processed', got.append, 1
        )
        tester.create_subscription(
            CompressedImage,
            '/cameras/left_hand_camera/image/processed/compressed',
            got_jpg.append,
            1,
        )

        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.add_node(tester)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        try:
            self.assertEqual(node.trigger_configure(), TransitionCallbackReturn.SUCCESS)
            self.assertEqual(node.trigger_activate(), TransitionCallbackReturn.SUCCESS)

            frame = Image(
                height=4,
                width=4,
                encoding='bgr8',
                step=12,
                data=np.zeros((4, 4, 3), dtype=np.uint8).tobytes(),
            )
            deadline = time.monotonic() + 5.0
            while not (got and got_jpg) and time.monotonic() < deadline:
                pub.publish(frame)
                time.sleep(0.05)

            self.assertTrue(got, 'expected processed image while active')
            self.assertTrue(got_jpg, 'expected compressed processed image while active')

            self.assertEqual(node.trigger_deactivate(), TransitionCallbackReturn.SUCCESS)
            self.assertEqual(node.trigger_cleanup(), TransitionCallbackReturn.SUCCESS)
        finally:
            executor.shutdown()
            spin_thread.join(timeout=1.0)
            tester.destroy_node()
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
