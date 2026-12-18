Kinematics and Self-Collision Safety
====================================

Differential Inverse Kinematics
-------------------------------

Each Baxter arm has 7 joints (``s0, s1, e0, e1, w0, w1, w2``) for a 6-DOF end-effector
pose. ``baxter_teleop`` solves cartesian twists using ``BoundedLeastSquaresIK``
(``baxter_teleop/differential_ik.py``):

- Enforces joint position and velocity limits as hard bounds so a joint reaching its limit
  saturates cleanly while the remaining joints continue realizing the hand twist.
- Uses lightweight null-space posture regularization (``posture_gain`` in ``teleop.yaml``)
  to keep elbows in comfortable configurations.

Pinocchio Self-Collision Guard
------------------------------

``RobotCollisionGuard`` (``baxter_teleop/safety.py``) evaluates collision pairs from the
``baxter_description`` URDF (including head keep-out spheres and the torso handle ring):

- **Velocity Damper (8 cm):** Smoothly scales down commanded motion approaching any
  collision pair starting at 8 cm clearance.
- **Hard Stop and Projection (3.5 cm):** Blocks steps toward an obstacle below 3.5 cm
  while allowing the operator to pull away freely.
- **Wrist-Down Exemption:** Same-arm links from ``w2`` down (wrist and gripper fingers)
  are exempt from self-checking against each other while remaining checked against the
  torso, head, and opposite arm.

.. note::

   **Placeholder:** Add diagram of collision primitives, damper curve, and TCP calibration.
