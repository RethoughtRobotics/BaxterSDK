"""Unit tests for the baxter_interface.sync module."""

import errno
import threading
import unittest

from baxter_interface import sync
import rclpy
from rclpy.executors import SingleThreadedExecutor


class TestSync(unittest.TestCase):
    """Exercise Signal, ReadyFlag, wait_ready, stream_until, and async run_timer."""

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

    def test_wait_ready_without_and_with_executor(self) -> None:
        node = rclpy.create_node('test_sync_ready_no_exec')
        try:
            flag = sync.ReadyFlag()
            timer = node.create_timer(0.02, flag.trigger)
            ok = sync.wait_ready(node, flag, timeout=1.0)
            node.destroy_timer(timer)
            self.assertTrue(ok)
        finally:
            node.destroy_node()

        node = rclpy.create_node('test_sync_ready_with_exec')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        try:
            flag = sync.ReadyFlag()
            timer = node.create_timer(0.02, flag.trigger)
            ok = sync.wait_ready(node, flag, timeout=1.0)
            node.destroy_timer(timer)
            self.assertTrue(ok)
        finally:
            executor.shutdown()
            spin_thread.join(timeout=1.0)
            node.destroy_node()

    def test_stream_until_without_and_with_executor(self) -> None:
        node = rclpy.create_node('test_sync_stream_no_exec')
        try:
            count = 0

            def body() -> None:
                nonlocal count
                count += 1

            ok = sync.stream_until(
                node,
                lambda: count >= 3,
                timeout=1.0,
                rate=100.0,
                body=body,
            )
            self.assertTrue(ok)
            self.assertGreaterEqual(count, 3)

            with self.assertRaises(OSError) as ctx:
                sync.stream_until(node, lambda: False, timeout=0.05, rate=100.0)
            self.assertEqual(ctx.exception.errno, errno.ETIMEDOUT)
        finally:
            node.destroy_node()

    def test_sequential_waits_and_idle_executor_on_same_node(self) -> None:
        node = rclpy.create_node('test_sync_seq_reuse')
        try:
            flag = sync.ReadyFlag()
            t1 = node.create_timer(0.01, flag.trigger)
            self.assertTrue(sync.wait_ready(node, flag, timeout=1.0))
            node.destroy_timer(t1)

            ticks = 0

            def tick() -> None:
                nonlocal ticks
                ticks += 1

            self.assertTrue(
                sync.stream_until(node, lambda: ticks >= 3, timeout=1.0, rate=100.0, body=tick)
            )

            # Attached executor not yet spinning (e.g. head_pan_gui) must still spin cleanly.
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            try:
                flag2 = sync.ReadyFlag()
                t2 = node.create_timer(0.01, flag2.trigger)
                self.assertTrue(sync.wait_ready(node, flag2, timeout=1.0))
                node.destroy_timer(t2)
            finally:
                executor.shutdown()
        finally:
            node.destroy_node()

    def test_run_timer_drives_async_action_coroutine(self) -> None:
        node = rclpy.create_node('test_sync_run_timer')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        ticks = 0

        async def drive() -> None:
            def step() -> bool:
                nonlocal ticks
                ticks += 1
                return ticks < 3

            await sync.run_timer(node, 0.01, step)

        try:
            task = executor.create_task(drive)
            executor.spin_until_future_complete(task, timeout_sec=1.0)
            self.assertTrue(task.done())
            self.assertEqual(ticks, 3)
        finally:
            executor.shutdown()
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
