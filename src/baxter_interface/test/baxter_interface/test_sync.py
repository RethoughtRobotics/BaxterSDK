"""Unit tests for the baxter_interface.sync module."""

import errno
import threading
import unittest

from baxter_interface import sync
import rclpy
from rclpy.executors import SingleThreadedExecutor


class TestSync(unittest.TestCase):
    """Exercise Signal, wait_for, and sleep_ros with and without an executor."""

    @classmethod
    def setUpClass(cls) -> None:
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        if rclpy.ok():
            rclpy.shutdown()

    def test_signal_connect_disconnect_and_self_disconnect(self) -> None:
        sig = sync.Signal()
        calls: list[int] = []

        def once(val: int) -> None:
            calls.append(val)
            sig.disconnect(once)

        sig.connect(once)
        sig(7)
        sig(8)
        self.assertEqual(calls, [7])

    def test_wait_for_without_executor_invokes_body_and_resolves(self) -> None:
        node = rclpy.create_node('test_sync_no_exec')
        try:
            count = 0

            def body() -> None:
                nonlocal count
                count += 1

            ok = sync.wait_for(
                node,
                lambda: count >= 3,
                timeout=1.0,
                rate=100.0,
                body=body,
            )
            self.assertTrue(ok)
            self.assertGreaterEqual(count, 3)
        finally:
            node.destroy_node()

    def test_wait_for_with_executor_uses_event_wait(self) -> None:
        node = rclpy.create_node('test_sync_with_exec')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        try:
            flag = threading.Event()
            timer = node.create_timer(0.05, flag.set)
            ok = sync.wait_for(node, flag.is_set, timeout=1.0, rate=100.0)
            node.destroy_timer(timer)
            self.assertTrue(ok)
        finally:
            executor.shutdown()
            spin_thread.join(timeout=1.0)
            node.destroy_node()

    def test_wait_for_timeout_raises_or_returns_false(self) -> None:
        node = rclpy.create_node('test_sync_timeout')
        try:
            with self.assertRaises(OSError) as ctx:
                sync.wait_for(
                    node,
                    lambda: False,
                    timeout=0.05,
                    rate=100.0,
                    timeout_msg='timed out intentionally',
                )
            self.assertEqual(ctx.exception.errno, errno.ETIMEDOUT)

            ok = sync.wait_for(
                node,
                lambda: False,
                timeout=0.05,
                rate=100.0,
                raise_on_error=False,
                timeout_msg='nonfatal timeout',
            )
            self.assertFalse(ok)
        finally:
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
