# Headless simulation image: MuJoCo Baxter, teleop, policy server and evaluator on ROS 2 (Jazzy/Kilted/Lyrical) with Zenoh.
ARG ROS_DISTRO=kilted
FROM ros:${ROS_DISTRO}-ros-base
ARG ROS_DISTRO=kilted

ENV DEBIAN_FRONTEND=noninteractive
# The teleop's ROS dependencies as rosdep resolves them (src/baxter_teleop/package.xml and those it
# depends on), the messages the policy server and evaluator use, bag storage, and EGL for MuJoCo.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rmw-zenoh-cpp \
        ros-${ROS_DISTRO}-pinocchio \
        ros-${ROS_DISTRO}-xacro \
        ros-${ROS_DISTRO}-robot-state-publisher \
        ros-${ROS_DISTRO}-tf2-ros \
        ros-${ROS_DISTRO}-control-msgs \
        ros-${ROS_DISTRO}-moveit-msgs \
        ros-${ROS_DISTRO}-rosbag2 \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
        ros-${ROS_DISTRO}-rosbag2-compression-zstd \
        python3-venv python3-pip python3-opencv python3-scipy python3-yaml python3-matplotlib python3-colcon-common-extensions \
        libegl1 libgl1 libglvnd0 libgles2 \
        ffmpeg git curl tmux \
    && rm -rf /var/lib/apt/lists/*

# uv for the baxter_mujoco and RethoughtAI venvs
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN curl -LsSf https://astral.sh/uv/0.9.28/install.sh | env UV_INSTALL_DIR=/usr/local/bin sh

# EGL through the NVIDIA container runtime (MuJoCo renders the cameras offscreen)
ENV NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics \
    MUJOCO_GL=egl \
    RMW_IMPLEMENTATION=rmw_zenoh_cpp
