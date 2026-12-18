VR Teleoperation
================

VR teleoperation drives one or both arms from Vive / SteamVR controllers via
``libsurvive_ros2`` and ``baxter_bringup``.

Prerequisites
-------------

- Baxter Bridge running and robot enabled.
- ``libsurvive_ros2`` publishing ``/vive/left/target`` and ``/vive/right/target``
  (``geometry_msgs/PoseStamped`` in each controller's anchor frame).

Verify VR Topics
----------------

.. code-block:: bash

   ros2 topic echo --once /vive/left/target
   ros2 topic echo --once /vive/right/target

Launch with ``baxter_bringup``
------------------------------

.. code-block:: bash

   source install/setup.bash

   # Both arms (defaults from baxter_bringup/config/robot.yaml and baxter_teleop/config/vr.yaml)
   ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=both

   # Single arm
   ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=left

   # Standing beside Baxter instead of facing Baxter
   ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=both swap:=true

Controller Controls
-------------------

- **Trackpad (Clutch):** Touch and hold to move the arm; release to hold position.
- **A Button:** Re-anchor the controller axes to your current hand orientation.
- **Trigger:** Close/open the gripper.
- **B Button / H Key / Navigator OK:** Move the arm to the untuck pose.
- **Cuff Squeeze:** Reposition the arm by hand at any time; cuff dash/circle buttons
  close/open the gripper.

.. note::

   **Placeholder:** Add controller button diagram, base station placement tips, and
   ``vr_axes_raw_id.yaml`` calibration guide.
