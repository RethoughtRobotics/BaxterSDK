Writing Your First ROS 2 Node
=============================

This tutorial shows how to use ``baxter_interface`` in a Python ROS 2 node to read joint
angles and command a small arm motion.

Minimal Example
---------------

.. code-block:: python

   import rclpy
   from baxter_interface import Gripper, Limb, RobotEnable


   def main():
       rclpy.init()
       node = rclpy.create_node('hello_baxter')

       rs = RobotEnable(node)
       rs.enable()

       limb = Limb(node, 'right')
       gripper = Gripper(node, 'right')

       angles = limb.joint_angles()
       node.get_logger().info(f'Current right joint angles: {angles}')

       # Command a small wrist rotation
       target = dict(angles)
       target['right_w2'] += 0.2
       limb.move_to_joint_positions(target, timeout=5.0)

       if gripper.calibrated():
           gripper.open()

       node.destroy_node()
       rclpy.shutdown()


   if __name__ == '__main__':
       main()

Key Differences from ROS 1 Baxter SDK
-------------------------------------

- Pass an active ``rclpy`` ``Node`` to ``Limb``, ``Gripper``, ``Head``, and ``RobotEnable``.
- ``baxter_interface`` uses executor-safe synchronization helpers (``baxter_interface.sync``)
  so blocking calls like ``move_to_joint_positions`` remain responsive.

.. note::

   **Placeholder:** Add a full package creation walkthrough (``ros2 pkg create``), multi-arm
   async patterns, and C++ ``ros2_control`` action client example.
