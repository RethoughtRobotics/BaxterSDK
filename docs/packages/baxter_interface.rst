baxter_interface
================

Python interface classes and action servers for controlling the Baxter Research Robot
in ROS 2.

Module Layout
-------------

- ``baxter_interface/``: ``limb.py``, ``gripper.py``, ``head.py``, ``camera.py``,
  ``digital_io.py``, ``analog_io.py``, ``navigator.py``, ``robot_enable.py``,
  ``settings.py``, ``sync.py``.
- ``gripper_action/`` and ``gripper_action_server.py``: gripper action server.
- ``head_action/`` and ``head_action_server.py``: head action server.

.. note::

   Arm trajectory execution uses ``baxter_ros2_control`` rather than the legacy ROS 1
   Python joint trajectory action server.
