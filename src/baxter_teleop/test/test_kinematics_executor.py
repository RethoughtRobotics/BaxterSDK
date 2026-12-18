"""measure_tcp_offset must keep a node attached to its executor (and clean up when standalone)."""

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor

from baxter_teleop.kinematics import ArmKinematics


class _FakeLimb:
    def endpoint_pose(self):
        return {'position': np.zeros(3)}


def test_measure_tcp_offset_preserves_existing_executor():
    rclpy.init()
    node = rclpy.create_node('test_measure_tcp_offset_keeps_executor')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        kin = ArmKinematics('left')
        q = np.zeros(7, dtype=np.float32)
        kin.measure_tcp_offset(
            node, _FakeLimb(), lambda: q, num_samples=2, sample_period=0.0, timeout=0.5, executor=executor
        )
        assert node in executor.get_nodes()
        assert node.executor is executor
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


def test_measure_tcp_offset_standalone_leaves_no_stale_executor():
    rclpy.init()
    node = rclpy.create_node('test_measure_tcp_offset_standalone')
    try:
        kin = ArmKinematics('left')
        q = np.zeros(7, dtype=np.float32)
        kin.measure_tcp_offset(
            node, _FakeLimb(), lambda: q, num_samples=2, sample_period=0.0, timeout=0.5
        )
        assert node.executor is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
