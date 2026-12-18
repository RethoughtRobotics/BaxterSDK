Control Modes
=============

Baxter exposes multiple low-level arm control modes through ``baxter_core_msgs/JointCommand``.
Different tools in this SDK select the mode best suited to their task.

Overview
--------

- **Position Mode:** Onboard joint position controller with built-in smoothing. Used by
  ``baxter_interface.Limb.move_to_joint_positions``, ``tuck_arms``, and ``baxter_ros2_control``.
- **Raw Position Mode (``raw_id``):** Direct high-rate joint position streaming without
  Baxter's onboard position filter. Used by ``baxter_teleop`` together with a Ruckig
  jerk-limited setpoint generator for responsive, smooth cartesian teleoperation.
- **Velocity Mode:** Direct joint velocity streaming (available as an alternate output
  in ``baxter_teleop``).
- **Torque Mode and Cuff Gravity Compensation:** Used for compliant hand guiding
  (cuff zero-G) and policy interventions (``--torque``).

``ros2_control`` vs ``baxter_teleop``
-------------------------------------

- Use ``baxter_ros2_control`` + ``baxter_moveit_config`` for collision-free point-to-point
  motion planning and standard ``FollowJointTrajectory`` clients.
- Use ``baxter_teleop`` + ``baxter_bringup`` for low-latency cartesian teleoperation
  (VR/keyboard), kinesthetic teaching, and closed-loop policy execution.

Control Loop Diagrams
---------------------

The four onboard arm control loops (from the archived Rethink Robotics SDK wiki):

.. figure:: ../_static/images/joint_position_control.png
   :alt: Baxter Joint Position Control loop
   :align: center
   :width: 80%

   Joint Position Control mode (onboard trajectory smoothing and spring/gravity compensation).

.. figure:: ../_static/images/raw_joint_position_control.png
   :alt: Baxter Raw Joint Position Control loop
   :align: center
   :width: 80%

   Raw Joint Position Control mode (direct high-rate setpoints used by ``baxter_teleop``).

.. figure:: ../_static/images/joint_velocity_control.png
   :alt: Baxter Joint Velocity Control loop
   :align: center
   :width: 80%

   Joint Velocity Control mode.

.. figure:: ../_static/images/joint_torque_control.png
   :alt: Baxter Joint Torque Control loop
   :align: center
   :width: 80%

   Joint Torque Control mode (used for compliant hand guiding and policy cuff corrections).
