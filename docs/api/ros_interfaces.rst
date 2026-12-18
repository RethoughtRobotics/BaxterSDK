ROS 2 Interfaces
================

Core Robot Topics
-----------------

.. list-table::
   :header-rows: 1
   :widths: 45 55

   * - Topic
     - Description
   * - ``/robot/state``
     - Assembly state (enabled, stopped, error, E-stop flags)
   * - ``/robot/joint_states``
     - Joint positions, velocities, and efforts for all joints
   * - ``/robot/limb/{left,right}/joint_command``
     - Arm joint commands (position, raw position, velocity, torque)
   * - ``/robot/limb/{left,right}/endpoint_state``
     - Forward-kinematics end-effector pose, twist, and wrench
   * - ``/robot/end_effector/{left,right}_gripper/command``
     - Gripper command topic
   * - ``/robot/xdisplay``
     - Head display image (1024x600 ``sensor_msgs/Image``)

Teleop and VR Topics
--------------------

- ``/vive/{left,right}/target``: Vive controller target pose (``geometry_msgs/PoseStamped``)
- ``/robot/limb/{left,right}/suppress_collision_avoidance``: onboard collision avoidance suppression

.. note::

   **Placeholder:** Add full tables for services, MoveIt2 / ``ros2_control`` actions, and
   policy plan topics.
