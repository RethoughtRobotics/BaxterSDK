Coordinate Frames
=================

Consistent frame conventions keep teleoperation, MoveIt2, and perception aligned.

Key Frames
----------

- ``base`` / ``torso``: Robot base frame (``+x`` forward, ``+y`` left, ``+z`` up).
- ``left_hand`` / ``right_hand``: Wrist mounting frames (``+z`` points out along the gripper).
- **TCP (Tool Center Point):** Measured automatically at teleop startup from Baxter's
  ``endpoint_state`` (accounting for the attached gripper and fingers), or overridden in
  ``baxter_teleop/config/teleop.yaml``.
- **VR Anchor Frame:** Gravity-aligned frame per Vive controller set when pressing ``A``
  to re-anchor, mapped into robot ``base`` axes by ``vr_axes_raw_id.yaml``.

.. note::

   **Placeholder:** Add TF tree diagram (``ros2 run tf2_tools view_frames``) and
   base/tool/VR axis illustrations.
