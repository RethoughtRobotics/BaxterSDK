About
=====

This is an open source ROS 2 port of the Baxter robot SDK originally developed by Rethink
Robotics. It supports ROS 2 Jazzy, Kilted, and Lyrical on Ubuntu 24.04 and 26.04 without
requiring ROS 1 on the developer workstation.

The project is hosted on GitHub under `RethoughtRobotics <https://github.com/RethoughtRobotics>`_.

ROS 1 Heritage
--------------

Baxter itself runs ROS 1 onboard. The `Baxter Bridge <https://github.com/RethoughtRobotics/baxter-zenoh>`_
is the only component that speaks ROS 1, running inside a container and bridging Baxter
topics to ROS 2 over Zenoh (``rmw_zenoh_cpp``).

Notice
------

This is an independent, community-maintained project. It is not affiliated with, endorsed
by, or associated with Rethink Robotics GmbH, the Hahn Group, or any of their subsidiaries.
Baxter and Sawyer are trademarks of their respective owners. This software is provided
without warranty of any kind. Contributors make no guarantees regarding fitness for a
particular purpose, safety, or regulatory compliance.
