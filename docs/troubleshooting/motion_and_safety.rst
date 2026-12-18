Motion, Teleop, and Safety Issues
=================================

Collision guard slows or blocks arm motion
------------------------------------------

``baxter_teleop`` logs a warning when ``RobotCollisionGuard`` damps or projects motion
near the head keep-out region, torso handle ring, or opposite arm. Pull the controller
away from the obstacle, or press ``B`` / ``H`` to return to the untuck pose.

Gripper does not respond to position commands
---------------------------------------------

Electric grippers must be calibrated once per power cycle:

.. code-block:: bash

   ros2 run baxter_tools calibrate_gripper -g left
   ros2 run baxter_tools calibrate_gripper -g right

VR axes feel rotated or mirrored
--------------------------------

- Press ``A`` on the controller while holding it in your neutral forward orientation to
  re-anchor its heading.
- If you are standing beside Baxter instead of facing Baxter, launch with ``swap:=true``.

.. note::

   **Placeholder:** Add troubleshooting for MoveIt2 planning failures, camera USB bandwidth
   limits, and Ruckig acceleration saturation.
