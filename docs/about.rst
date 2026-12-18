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

Original Rethink Robotics Documentation Archive
-----------------------------------------------

The original ``sdk.rethinkrobotics.com`` wiki is no longer online, but snapshots are
preserved on the Internet Archive Wayback Machine and on GitHub:

- `Original Baxter SDK Wiki Home (Wayback Machine) <https://web.archive.org/web/20230128035024/https://sdk.rethinkrobotics.com/wiki/Home>`_
- `Hardware Specifications (Wayback Machine) <https://web.archive.org/web/20221126215159/https://sdk.rethinkrobotics.com/wiki/Hardware_Specifications>`_
- `Arm Control Modes (Wayback Machine) <https://web.archive.org/web/20221005145233/https://sdk.rethinkrobotics.com/wiki/Arm_Control_Modes>`_
- `RethinkRobotics GitHub Organization <https://github.com/RethinkRobotics>`_

Legal Notice and Disclaimer
---------------------------

This is an independent, community-maintained open source project. It is not affiliated
with, sponsored by, endorsed by, or associated with Rethink Robotics, Rethink Robotics
GmbH, the Hahn Group, or any of their subsidiaries, affiliates, or successors.

The original code, documentation, and tooling authored in this repository are not the
intellectual property of Rethink Robotics. Historical reference diagrams cited from the
archived public Rethink Robotics SDK wiki remain the property of their respective rights
holders and are included strictly for technical interoperability and educational
reference.

Baxter, Sawyer, and Rethink Robotics are trademarks or registered trademarks of their
respective owners.

THIS SOFTWARE AND DOCUMENTATION ARE PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE, SAFETY, REGULATORY COMPLIANCE, AND NONINFRINGEMENT.
IN NO EVENT SHALL THE AUTHORS OR CONTRIBUTORS BE LIABLE FOR ANY CLAIM, DAMAGES, OR OTHER
LIABILITY ARISING FROM THE USE OF THIS SOFTWARE OR HARDWARE.
