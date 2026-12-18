baxter_teleop
=============

Cartesian teleoperation and policy execution runtime for Baxter arms.

Key Modules
-----------

- ``teleop.py`` and ``cli.py``: main control loop and ``baxter_teleop`` CLI node.
- ``kinematics.py`` and ``differential_ik.py``: Pinocchio arm chain and ``BoundedLeastSquaresIK``.
- ``servo.py``: cartesian pose-to-twist servo.
- ``safety.py``: ``RobotCollisionGuard`` (Pinocchio velocity damper + hard stop) and limits.
- ``inputs/``: ``keyboard.py``, ``vr.py``, ``cuff.py``, ``plan.py``.
- ``outputs/``: ``raw_position.py`` (with ``setpoint.py`` Ruckig generator), ``velocity.py``, ``replay_stream.py``.
- ``config/``: ``teleop.yaml``, ``vr.yaml``, ``vr_axes_raw_id.yaml``, ``vr_axes_policy.yaml``.

See :doc:`../tutorials/teleop_keyboard`, :doc:`../tutorials/teleop_vr`, and
:doc:`../configuration/teleop_and_vr_config`.
