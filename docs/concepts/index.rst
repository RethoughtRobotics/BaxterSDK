Concepts
========

Architecture and design concepts behind the Baxter ROS 2 SDK.

System Architecture
-------------------

Baxter runs ROS 1 onboard its internal computer. Rather than modifying the onboard OS or
requiring ROS 1 on your workstation, the stack splits cleanly into three layers:

1. **Onboard Robot (ROS 1):** Baxter firmware and low-level joint controllers.
2. **Baxter Bridge (``baxter-zenoh``):** Containerized ROS 1 / ROS 2 bridge using
   ``rmw_zenoh_cpp``.
3. **Baxter ROS 2 SDK (this repository):** Native ROS 2 interfaces, ``ros2_control``,
   MoveIt2, cartesian teleoperation, bringup, and MuJoCo simulation.

Topics in this Section
----------------------

- :doc:`control_modes`: how position, raw position, velocity, torque, and ``ros2_control``
  modes work.
- :doc:`kinematics_and_safety`: differential IK, redundancy resolution, and the Pinocchio
  self-collision guard.
- :doc:`coordinate_frames`: TF tree, base vs tool frames, TCP offset, and VR anchor frames.

.. figure:: ../_static/images/overview.png
   :alt: Baxter ROS 2 SDK and Baxter Bridge architecture overview
   :align: center
   :width: 90%

   High-level architecture connecting Baxter's onboard ROS 1 stack to ROS 2 over Zenoh.
