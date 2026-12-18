Installation
============

Supported Platforms
-------------------

- **Ubuntu 24.04:** ROS 2 Jazzy or ROS 2 Kilted
- **Ubuntu 26.04:** ROS 2 Lyrical

Prerequisites
-------------

- ROS 2 desktop installation (Jazzy, Kilted, or Lyrical)
- ``rmw_zenoh_cpp`` (``sudo apt install ros-${ROS_DISTRO}-rmw-zenoh-cpp``)
- ``colcon`` and ``rosdep``
- ``uv`` (for optional Python extras such as ``ruckig`` and MuJoCo simulation)

Clone and Build
---------------

.. code-block:: bash

   git clone https://github.com/RethoughtRobotics/BaxterSDK.git
   cd BaxterSDK

Optional: Third-Eye Camera (ZED 2i or Intel RealSense)
------------------------------------------------------

If you use an overhead third-eye camera (for recording, live inpainting, or policy execution),
install its driver before running ``rosdep`` and ``colcon build``:

.. code-block:: bash

   # ZED 2i (imports zed-ros2-wrapper and zed-ros2-interfaces into src/)
   vcs import src < baxter.repos

   # Or Intel RealSense (pass camera_type:=realsense to robot.launch.py)
   sudo apt install "ros-${ROS_DISTRO}-realsense2-camera"

Then install dependencies and build the workspace:

.. code-block:: bash

   rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -r -y
   colcon build --base-paths src --symlink-install
   source install/setup.bash   # or setup.zsh in zsh

Optional: Teleop and Simulation Python Environment
--------------------------------------------------

``baxter_teleop`` uses ``ruckig`` for jerk-limited trajectory generation, and
``baxter_mujoco`` uses its own ``uv`` environment.

.. code-block:: bash

   bash scripts/setup_uv.sh

Optional: Remote GPU Server (Inpainting and Policy Inference)
-------------------------------------------------------------

If you offload live camera inpainting (``ros2_inpaint``) or policy inference and training
(``RethoughtAI``) to a remote GPU server over SSH, copy the template ``server.example.yaml``
to ``server.yaml`` in each repository and set your SSH host and GPU index:

.. code-block:: bash

   # Live inpainting (ros2_inpaint)
   cd ros2_inpaint
   cp server.example.yaml server.yaml
   # Edit server.yaml (host, topic, gpu), then start:
   scripts/run_inpaint --server

   # Policy serving and training (RethoughtAI)
   cd ../rethought_ai
   cp server.example.yaml server.yaml
   # Edit server.yaml (host, gpu, models)

Requirements on the GPU server: passwordless SSH access, Docker with the NVIDIA Container
Toolkit, and Hugging Face credentials if pulling gated models. Keep clocks within 0.5 s
between your workstation and the GPU server for Zenoh timestamps.

Verify the Installation
-----------------------

Confirm the packages are visible to ROS 2:

.. code-block:: bash

   source install/setup.bash
   ros2 pkg list | grep baxter

You should see ``baxter_bringup``, ``baxter_core_msgs``, ``baxter_description``,
``baxter_examples``, ``baxter_interface``, ``baxter_moveit_config``, ``baxter_ros2_control``,
``baxter_teleop``, and ``baxter_tools``.
