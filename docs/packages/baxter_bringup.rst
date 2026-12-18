baxter_bringup
==============

Unified ROS 2 launch bringup package for VR teleoperation, kinesthetic teaching, and
policy execution.

Key Files
---------

- ``launch/robot.launch.py``: top-level launch file composing teleop, cameras, and optional recording.
- ``config/robot.yaml``: default stack composition.
- ``test/test_robot_launch.py``: launch argument and config overlay integration tests.

See :doc:`../configuration/bringup_config` and :doc:`../tutorials/teleop_vr` for usage.
