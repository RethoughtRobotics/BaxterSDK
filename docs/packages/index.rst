Packages
========

Overview of every ROS 2 package in ``BaxterSDK``.

.. list-table::
   :header-rows: 1
   :widths: 28 72

   * - Package
     - Purpose
   * - :doc:`baxter_bringup`
     - Unified ROS 2 launch bringup (``robot.launch.py``) and ``config/robot.yaml``
   * - :doc:`baxter_teleop`
     - Cartesian teleoperation (VR, keyboard, cuff), policy plan execution, and self-collision guard
   * - :doc:`baxter_ros2_control`
     - ``ros2_control`` hardware interface for standard trajectory controllers
   * - :doc:`baxter_moveit_config`
     - MoveIt2 configuration, SRDF, and RViz launch files
   * - :doc:`baxter_mujoco`
     - Standalone MuJoCo physics simulator with ROS 2 topic bridge
   * - :doc:`baxter_interface`
     - Python SDK (``Limb``, ``Gripper``, ``Head``, ``Camera``, I/O, action servers)
   * - :doc:`baxter_tools`
     - CLI utilities (``enable_robot``, ``tuck_arms``, ``camera_control``, calibration)
   * - :doc:`baxter_examples`
     - Ported Rethink Robotics example scripts
   * - :doc:`baxter_common`
     - ``baxter_core_msgs``, ``baxter_maintenance_msgs``, ``baxter_description``, ``rethink_ee_description``
