Examples Walkthrough
====================

``baxter_examples`` ports the classic Rethink Robotics SDK examples to ROS 2. Make sure
the robot is enabled and untucked before running motion examples.

Gripper Cuff Control
--------------------

Use the wrist cuff dash/circle buttons to close and open the grippers while moving the
arms by hand:

.. code-block:: bash

   ros2 run baxter_examples gripper_cuff_control

Joint Recorder and Playback
---------------------------

Record a demonstration by guiding the arms with the cuffs, then replay it:

.. code-block:: bash

   # Record joint positions and gripper commands to a CSV file
   ros2 run baxter_examples joint_recorder -f /tmp/demo.csv

   # Replay the recorded trajectory
   ros2 run baxter_examples joint_playback -f /tmp/demo.csv

Head Wobbler and Display
------------------------

.. code-block:: bash

   # Pan the head back and forth
   ros2 run baxter_examples head_wobbler

   # Display an image (1024x600) on Baxter's head screen
   ros2 run baxter_examples xdisplay_image -f /path/to/image.png

   # Interactive head pan slider GUI
   ros2 run baxter_examples head_pan_gui

Navigator and I/O Examples
--------------------------

.. code-block:: bash

   # Inspect torso and arm navigator wheel/button events
   ros2 run baxter_examples navigator_io

   # Ramp an analog I/O output
   ros2 run baxter_examples analog_io_rampup

Action Client Examples
----------------------

Run the corresponding action server from ``baxter_interface`` in one terminal and the
example client in another:

.. code-block:: bash

   # Terminal 1
   ros2 run baxter_interface gripper_action_server

   # Terminal 2
   ros2 run baxter_examples gripper_action_client

.. code-block:: bash

   # Terminal 1
   ros2 run baxter_interface head_action_server

   # Terminal 2
   ros2 run baxter_examples head_action_client

Joystick Joint Teleop
---------------------

Requires ``ros-${ROS_DISTRO}-joy``:

.. code-block:: bash

   ros2 launch baxter_examples joint_position_joystick.launch.xml joystick:=xbox

.. note::

   **Placeholder:** Add expected output, key bindings, and troubleshooting tips for each
   example script.
