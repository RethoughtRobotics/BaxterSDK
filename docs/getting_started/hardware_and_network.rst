Hardware and Network Setup
==========================

This guide covers powering on Baxter, connecting your workstation over Ethernet, and
starting the Baxter Bridge.

Hardware Overview
-----------------

- **Arms:** Two 7-DOF series-elastic arms (``left`` and ``right``), joints ``s0, s1, e0, e1, w0, w1, w2``.
- **End Effectors:** Electric parallel grippers or vacuum grippers mounted at each wrist.
- **Cuffs and Navigators:** Wrist cuff rings for zero-G hand guiding, plus cuff buttons and
  torso navigator wheels.
- **Cameras:** Head camera and left/right wrist cameras (at most two onboard cameras can
  stream simultaneously due to Baxter's internal USB bandwidth).
- **Head Display:** 1024x600 screen (``/robot/xdisplay``).

.. figure:: ../_static/images/baxter_joint_names.png
   :alt: Baxter 7-DOF arm joint naming diagram
   :align: center
   :width: 55%

   Baxter 7-DOF arm joint naming (``s0, s1, e0, e1, w0, w1, w2``). Source: archived Rethink Robotics SDK wiki.

.. figure:: ../_static/images/baxter_link_lengths.png
   :alt: Baxter arm link lengths and physical dimensions
   :align: center
   :width: 65%

   Baxter link lengths and dimensions. Source: archived Rethink Robotics SDK wiki.

Workspace Range of Motion
-------------------------

.. figure:: ../_static/images/baxter_range_motion_1.png
   :alt: Baxter workspace range of motion view 1
   :align: center
   :width: 65%

   Workspace envelope (top/front reach). Source: archived Rethink Robotics SDK wiki.

.. figure:: ../_static/images/baxter_range_motion_2.png
   :alt: Baxter workspace range of motion view 2
   :align: center
   :width: 55%

   Workspace envelope (side reach). Source: archived Rethink Robotics SDK wiki.

Network Connection
------------------

Connect your developer workstation to Baxter over Ethernet (direct link or dedicated lab
LAN). Confirm the workstation can reach Baxter's hostname or IP address before starting
the bridge.

.. code-block:: bash

   ping <baxter-hostname-or-ip>

Starting the Baxter Bridge
--------------------------

Baxter runs ROS 1 onboard. The `Baxter Bridge <https://github.com/RethoughtRobotics/baxter-zenoh>`_
runs in a Docker container and bridges Baxter's ROS 1 topics into ROS 2 via ``rmw_zenoh_cpp``.

Start the bridge in a dedicated terminal before running any ROS 2 commands in this SDK.

.. note::

   **Placeholder:** Link exact ``baxter-zenoh`` launch command, ``RMW_IMPLEMENTATION=rmw_zenoh_cpp``
   environment variables, and static IP / router setup instructions.
