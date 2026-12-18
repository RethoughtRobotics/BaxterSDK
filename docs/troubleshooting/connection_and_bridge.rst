Connection and Bridge Issues
============================

No messages on ``/robot/joint_states`` or ``/robot/state``
----------------------------------------------------------

1. Confirm the Baxter Bridge container (``baxter-zenoh``) is running without errors.
2. Confirm ``RMW_IMPLEMENTATION=rmw_zenoh_cpp`` is exported in your terminal.
3. Confirm the workspace is sourced (``source install/setup.bash``).

Robot will not enable
---------------------

1. Check that the physical E-Stop is released (twisted out).
2. Check the head display for any hardware fault banners.
3. Inspect the current state and reset faults:

.. code-block:: bash

   ros2 run baxter_tools enable_robot -s
   ros2 run baxter_tools enable_robot -r
   ros2 run baxter_tools enable_robot -e

.. note::

   **Placeholder:** Add Zenoh router port diagnostics and multi-machine firewall notes.
