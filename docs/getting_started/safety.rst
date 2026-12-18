Safety Guide
============

Read this page before enabling the robot for the first time.

.. warning::

   Always keep the physical Emergency Stop (E-Stop) button within reach when running new
   scripts, teleoperation, or motion planners.

Physical Safety
---------------

- **Emergency Stop (E-Stop):** Pressing the red E-Stop cuts motor power immediately. Twist
  to release, then re-enable the robot through software.
- **Gravity-Balanced Springs:** Baxter's shoulders contain mechanical counterbalance springs.
  When disabled or E-stopped, the arms can still drift slowly or settle under load.
- **Workspace Clearance:** Keep the area around both arms, the torso handle ring, and the
  head screen clear before running ``tuck_arms`` or any automated trajectory.
- **Pinch Points:** Keep hands clear of elbow joints (``e0``, ``e1``), wrist joints, and
  electric gripper fingers during calibration and closing commands.

Interactive Cuff (Zero-G Mode)
------------------------------

Squeezing the cuff ring around either wrist places that arm into Baxter's onboard gravity
compensation mode so you can move it safely by hand. Releasing the cuff holds the arm in
place.

Software Safety Layers
----------------------

1. **Onboard Baxter Safety:** Baxter runs its own collision avoidance and joint limit
   checks onboard.
2. **Teleop Self-Collision Guard:** ``baxter_teleop`` runs a Pinocchio-based collision guard
   with a smooth velocity damper starting at 8 cm clearance down to a 3.5 cm hard stop,
   covering the torso, torso handle ring, head keep-out region, and arm-to-arm contacts.
3. **Speed and Acceleration Limits:** Joint velocity and acceleration limits are enforced
   in ``baxter_teleop/config/teleop.yaml`` and ``baxter_ros2_control``.

.. note::

   **Placeholder:** Add lab safety checklist, photos of E-stop and cuff locations, and
   pre-operation inspection diagram.
