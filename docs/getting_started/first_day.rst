First Day Quickstart
====================

Follow this checklist once Baxter is powered on, the E-Stop is released, and the Baxter
Bridge is running.

Prerequisites
-------------

- Baxter is powered on and booted (eyes visible on the head display).
- The Baxter Bridge container is running.
- You have sourced the workspace in your terminal:

.. code-block:: bash

   source install/setup.bash
   export RMW_IMPLEMENTATION=rmw_zenoh_cpp

Step 1: Verify Communication
----------------------------

Check that joint states and robot state are streaming from the bridge:

.. code-block:: bash

   ros2 topic echo --once /robot/state
   ros2 topic echo --once /robot/joint_states

If nothing appears, see :doc:`../troubleshooting/connection_and_bridge`.

Step 2: Enable the Robot
------------------------

.. code-block:: bash

   ros2 run baxter_tools enable_robot -e

Check the current status at any time with:

.. code-block:: bash

   ros2 run baxter_tools enable_robot -s

Step 3: Untuck the Arms
-----------------------

Stand clear of both arms and move them to the ready (untuck) pose:

.. code-block:: bash

   ros2 run baxter_tools tuck_arms -u

You can also untuck a single arm (``ros2 run baxter_tools tuck_arms -u left`` or ``right``).

Step 4: Calibrate the Grippers
------------------------------

Electric grippers must be calibrated once after power-on before commanding positions:

.. code-block:: bash

   ros2 run baxter_tools calibrate_gripper -g left
   ros2 run baxter_tools calibrate_gripper -g right

Step 5: Run Your First Demo
---------------------------

Try cuff-controlled gripper grasping (squeeze the cuff dash/circle buttons to close/open):

.. code-block:: bash

   ros2 run baxter_examples gripper_cuff_control

Or move an arm with keyboard cartesian teleop:

.. code-block:: bash

   ros2 run baxter_teleop baxter_teleop --arm right --input keyboard

Step 6: Tuck and Disable When Done
----------------------------------

When finished with your session, tuck both arms safely (tucking both arms automatically
disables the robot once complete):

.. code-block:: bash

   ros2 run baxter_tools tuck_arms -t

Next Steps
----------

- Explore all utilities in :doc:`../tutorials/basic_tools`.
- Run every example in :doc:`../tutorials/examples_walkthrough`.
- Set up VR teleop in :doc:`../tutorials/teleop_vr` or MoveIt2 in :doc:`../tutorials/moveit2`.
