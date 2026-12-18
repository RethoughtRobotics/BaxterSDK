Baxter ROS 2 SDK
================

A community-maintained ROS 2 port of the Baxter robot SDK, with MoveIt2 integration,
cartesian teleoperation, policy execution, and MuJoCo simulation.

.. figure:: _static/images/overview.png
   :alt: Baxter ROS 2 SDK and Baxter Bridge architecture overview
   :align: center
   :width: 90%

   System overview: Baxter Bridge connecting the onboard ROS 1 robot to the ROS 2 SDK.

.. note::

   New to Baxter? Start with :doc:`getting_started/index` to review safety, connect the
   Baxter Bridge, install the workspace, and run your first arm motion.

.. toctree::
   :maxdepth: 2
   :caption: Getting Started

   getting_started/index
   getting_started/safety
   getting_started/hardware_and_network
   getting_started/installation
   getting_started/first_day

.. toctree::
   :maxdepth: 2
   :caption: Tutorials

   tutorials/index
   tutorials/basic_tools
   tutorials/examples_walkthrough
   tutorials/teleop_keyboard
   tutorials/teleop_vr
   tutorials/kinesthetic_and_policy
   tutorials/moveit2
   tutorials/simulation_mujoco
   tutorials/writing_a_node

.. toctree::
   :maxdepth: 2
   :caption: Concepts

   concepts/index
   concepts/control_modes
   concepts/kinematics_and_safety
   concepts/coordinate_frames

.. toctree::
   :maxdepth: 2
   :caption: Configuration Guide

   configuration/index
   configuration/bringup_config
   configuration/teleop_and_vr_config
   configuration/tuning_guide

.. toctree::
   :maxdepth: 2
   :caption: Packages

   packages/index
   packages/baxter_bringup
   packages/baxter_teleop
   packages/baxter_ros2_control
   packages/baxter_moveit_config
   packages/baxter_mujoco
   packages/baxter_interface
   packages/baxter_tools
   packages/baxter_examples
   packages/baxter_common

.. toctree::
   :maxdepth: 2
   :caption: API Reference

   api/index
   api/python_sdk
   api/ros_interfaces

.. toctree::
   :maxdepth: 2
   :caption: Troubleshooting & About

   troubleshooting/index
   troubleshooting/connection_and_bridge
   troubleshooting/motion_and_safety
   about
