Kinesthetic Teaching and Policy Execution
=========================================

``baxter_bringup`` uses ``mode:=policy`` for both hand-guided kinesthetic teaching and
learned policy execution with cuff interventions:

.. code-block:: bash

   ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both

   # With a recording session name
   ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both session:=my_demo

By default (``torque:=true`` in ``baxter_teleop/config/vr.yaml``), squeezing the cuff
hands the arm smoothly to the robot-side torque loop so you can teach or correct by hand,
then holds or resumes plan execution when you release the cuff. Arm IO homing and
``/teleop/{left,right}/tcp`` publishing remain active throughout.
