Configuration Guide
===================

Configuration in the Baxter ROS 2 SDK is split cleanly by ownership across three YAML
files so stack composition, operator preferences, and robot physics never collide:

1. ``baxter_bringup/config/robot.yaml``: stack composition (mode, arm, cameras, sim, session).
2. ``baxter_teleop/config/vr.yaml``: VR, operator stance, gripper, and policy correction defaults.
3. ``baxter_teleop/config/teleop.yaml``: robot arm physics, joint limits, and TCP offset.

See :doc:`bringup_config`, :doc:`teleop_and_vr_config`, and :doc:`tuning_guide`.
