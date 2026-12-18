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

.. note::

   **Placeholder:** Add labeled hardware overview diagram and joint naming figure.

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
