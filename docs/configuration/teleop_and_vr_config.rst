Teleop and VR Configuration
===========================

VR and Operator Defaults (``vr.yaml``)
--------------------------------------

``baxter_teleop/config/vr.yaml`` controls VR tracking responsiveness, operator stance,
gripper mode, and policy cuff behavior:

.. code-block:: yaml

   vr_gain: 2.0
   vr_linear_speed: 0.3
   vr_angular_speed: 1.0
   vr_config: vr_axes_raw_id.yaml
   swap: false
   no_gripper: false
   binary_gripper: ''
   suppress_collision_avoidance: false
   torque: true

Robot Arm Physics (``teleop.yaml``)
-----------------------------------

``baxter_teleop/config/teleop.yaml`` controls the low-level output mode, Ruckig
acceleration scaling, joint limits, and TCP offset:

.. code-block:: yaml

   defaults:
     output: raw_id
     servo_feedback: setpoint
     posture_gain: 0.5
     joint_accel_scale: 0.5

   joint_limits:
     velocity: [1.2, 1.2, 1.2, 1.2, 3.2, 3.2, 3.2]
     acceleration: [4.0, 4.0, 4.0, 4.0, 6.0, 6.0, 6.0]
     position_low: [-1.70168, -2.147, -3.05418, 0.35, -3.059, -1.5708, -3.059]
     position_high: [1.70168, 1.047, 3.05418, 2.618, 3.059, 2.094, 3.059]

   tcp:
     offset: measured

VR Axis Maps
------------

- ``config/vr_axes_raw_id.yaml``: default signed axis map for VR teleop.
- ``config/vr_axes_policy.yaml``: signed axis map for policy-aligned coordinate conventions.

.. note::

   **Placeholder:** Add guide for remapping ``linear_axes`` and ``angular_axes`` for custom
   VR controllers or operator orientations.
