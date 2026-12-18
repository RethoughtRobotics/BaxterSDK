MuJoCo Simulation
=================

``baxter_mujoco`` provides a standalone MuJoCo simulation of Baxter that exposes the same
ROS 2 topics as the real robot bridge, allowing you to test teleop, tools, MoveIt2, and
policies without hardware.

One-Time Setup
--------------

``baxter_mujoco`` manages its own Python environment via ``uv``:

.. code-block:: bash

   cd src/baxter_mujoco
   uv sync

Launch the Simulator
--------------------

From the workspace root:

.. code-block:: bash

   src/baxter_mujoco/launch_sim.sh --ros

Connect the ROS 2 Stack
-----------------------

In a second terminal, run ``baxter_bringup`` with ``sim:=true`` (which disables hardware
camera drivers):

.. code-block:: bash

   source install/setup.bash
   ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=both sim:=true

You can also run ``baxter_tools``, ``baxter_examples``, or ``baxter_moveit_config``
against the simulator using the exact same commands as on hardware.

.. note::

   **Placeholder:** Document MuJoCo scene customization, simulated cameras, and headless
   rendering options.
