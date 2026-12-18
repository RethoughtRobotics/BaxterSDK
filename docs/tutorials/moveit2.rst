MoveIt2 Motion Planning
=======================

``baxter_moveit_config`` integrates Baxter with MoveIt2 using ``baxter_ros2_control`` as
the hardware interface.

Prerequisites
-------------

- Baxter Bridge running (or MuJoCo simulation running).
- Robot enabled and untucked:

.. code-block:: bash

   ros2 run baxter_tools enable_robot -e
   ros2 run baxter_tools tuck_arms -u

Launch MoveIt2 with RViz
------------------------

.. code-block:: bash

   source install/setup.bash
   ros2 launch baxter_moveit_config baxter.launch.py

This starts ``baxter_ros2_control``, loads the arm ``JointTrajectoryController``
instances, starts ``move_group``, and opens RViz with the MotionPlanning plugin.

Planning a Motion in RViz
-------------------------

1. Select a planning group (``left_arm``, ``right_arm``, or ``both_arms``).
2. Drag the interactive marker to a target pose.
3. Click **Plan** to preview the collision-checked trajectory, then **Execute** to move
   the robot.

.. note::

   **Placeholder:** Add RViz screenshot, fake-hardware demo launch instructions
   (``demo.launch.py``), and programmatic MoveIt2 Python/C++ planning examples.
