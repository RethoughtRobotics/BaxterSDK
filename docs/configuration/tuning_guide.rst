Tuning Guide
============

Guidelines for tuning teleoperation responsiveness, smoothness, and safety margins.

Speed and Smoothness
--------------------

- **``vr_linear_speed`` / ``vr_angular_speed`` (``vr.yaml``):** Cap cartesian TCP speed
  (defaults: ``0.3`` m/s and ``1.0`` rad/s).
- **``joint_accel_scale`` (``teleop.yaml``):** Scales joint acceleration limits in the
  Ruckig setpoint generator (default ``0.5``). Lower for gentler starts and stops; raise
  up to ``1.0`` for snappier tracking.
- **``posture_gain`` (``teleop.yaml``):** Null-space posture regularization weight.

.. note::

   **Placeholder:** Add empirical tuning recipes for precision manipulation vs fast
   pick-and-place, plus MoveIt2 velocity/acceleration scaling factors.
