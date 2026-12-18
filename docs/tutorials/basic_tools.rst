Basic Robot Tools
=================

``baxter_tools`` provides command-line utilities for robot state, arm posture,
calibration, and onboard cameras.

Enable, Disable, and Reset
--------------------------

.. code-block:: bash

   ros2 run baxter_tools enable_robot -s   # show current state
   ros2 run baxter_tools enable_robot -e   # enable motors
   ros2 run baxter_tools enable_robot -d   # disable motors
   ros2 run baxter_tools enable_robot -r   # reset faults
   ros2 run baxter_tools enable_robot -S   # software stop

Tuck and Untuck Arms
--------------------

.. code-block:: bash

   ros2 run baxter_tools tuck_arms -u        # untuck both arms
   ros2 run baxter_tools tuck_arms -t        # tuck both arms (disables robot when done)
   ros2 run baxter_tools tuck_arms -u left   # untuck left arm only
   ros2 run baxter_tools tuck_arms -t right  # tuck right arm only

When tucking a single arm while the other arm is free, the robot stays enabled so the
other arm remains under control. Tucking the second arm disables the robot once both arms
are tucked.

Calibrate Grippers and Arms
---------------------------

.. code-block:: bash

   ros2 run baxter_tools calibrate_gripper -g left
   ros2 run baxter_tools calibrate_gripper -g right

   # Arm tare / calibration (see --help before running)
   ros2 run baxter_tools calibrate_arm --help

Onboard Camera Control
----------------------

Baxter has three onboard cameras (``head_camera``, ``left_hand_camera``,
``right_hand_camera``) and supports at most two active streams at once.

.. code-block:: bash

   ros2 run baxter_tools camera_control -l                           # list cameras
   ros2 run baxter_tools camera_control -c head_camera               # close head camera
   ros2 run baxter_tools camera_control -o left_hand_camera -r 640x400
   ros2 run baxter_tools camera_control -o right_hand_camera -r 640x400
