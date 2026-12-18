Kinesthetic Teaching and Policy Execution
=========================================

``baxter_bringup`` supports two additional modes alongside VR teleop: kinesthetic
teaching by hand and learned policy execution with human cuff interventions.

Kinesthetic Teaching (``mode:=hand``)
-------------------------------------

Move the arms directly by squeezing the wrist cuffs (gravity compensation), while
optionally recording cameras and robot state:

.. code-block:: bash

   ros2 launch baxter_bringup robot.launch.py mode:=hand arm:=both

   # With a recording session name
   ros2 launch baxter_bringup robot.launch.py mode:=hand arm:=both session:=my_demo

Policy Execution (``mode:=policy``)
-----------------------------------

Run a policy server that publishes cartesian plans to ``baxter_teleop``'s plan executor:

.. code-block:: bash

   ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both

By default (``torque:=true`` in ``baxter_teleop/config/vr.yaml``), squeezing the cuff
during policy execution hands the arm smoothly to the robot-side torque loop so you can
guide or correct the motion, then resumes plan execution when you release the cuff.

.. note::

   **Placeholder:** Document the policy plan topic contract, action lead conventions, and
   integration with external policy servers.
