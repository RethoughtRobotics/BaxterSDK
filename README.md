# BringBackBaxter

![ROS2 Jazzy](https://img.shields.io/badge/ROS2_Jazzy-compatible-brightgreen?logo=ros&logoColor=white)
![ROS2 Kilted](https://img.shields.io/badge/ROS2_Kilted-compatible-brightgreen?logo=ros&logoColor=white)
![ROS2 Lyrical](https://img.shields.io/badge/ROS2_Lyrical-compatible-brightgreen?logo=ros&logoColor=white)
![MoveIt2](https://img.shields.io/badge/MoveIt2-compatible-blue)

![Baxter Bridge overview diagram](assets/overview.png)

ROS 2 port of the Baxter robot SDK, MoveIt2 integration, cartesian teleoperation, and MuJoCo simulation. Hardware operation requires the [Baxter Bridge](https://github.com/RethoughtRobotics/baxter-zenoh) to be running.

---

```bash
git clone git@github.com:RethoughtRobotics/BaxterSDK.git
cd BaxterSDK
```

## 1. One-time setup

**Optional: third-eye camera driver (ZED 2i or Intel RealSense)**

```bash
# ZED 2i (imports zed-ros2-wrapper and zed-ros2-interfaces into src/)
vcs import src < baxter.repos

# Or Intel RealSense (pass camera_type:=realsense to robot.launch.py)
sudo apt install "ros-${ROS_DISTRO}-realsense2-camera"
```

**Install dependencies and Python teleop venv**

```bash
rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -r -y
bash scripts/setup_uv.sh
```

**Build**

```bash
colcon build --base-paths src --symlink-install
source install/setup.bash
```

---

## 2. Each session

Start the [Baxter Bridge](https://github.com/RethoughtRobotics/baxter-zenoh) first in a separate terminal, then source the workspace:

```bash
source install/setup.bash
```

### MoveIt2 with RViz

```bash
ros2 run baxter_tools enable_robot -e
ros2 launch baxter_moveit_config baxter.launch.py
```

`baxter_moveit_config` starts `baxter_ros2_control` automatically and exposes the standard `FollowJointTrajectory` action servers for both arms.

### Bringup (VR teleop, kinesthetic teaching, or policy execution)

```bash
# VR teleop (defaults from baxter_bringup/config/robot.yaml and baxter_teleop/config/vr.yaml)
ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=both

# Kinesthetic teaching by hand (with cuff gravity compensation)
ros2 launch baxter_bringup robot.launch.py mode:=hand arm:=both

# Policy execution with cuff torque corrections
ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both
```

See [baxter_bringup/README.md](src/baxter_bringup/README.md) and [baxter_teleop/README.md](src/baxter_teleop/README.md) for configuration options and keyboard teleop usage.

### MuJoCo simulation

```bash
src/baxter_mujoco/launch_sim.sh --ros
```

Then run MoveIt2 or bringup with `sim:=true` (for example, `ros2 launch baxter_bringup robot.launch.py mode:=vr sim:=true`).

---

## 3. Examples

```bash
# Tuck or untuck arms
ros2 run baxter_tools tuck_arms -u
ros2 run baxter_tools tuck_arms -t

# Joint position file playback
ros2 run baxter_examples joint_position_file_playback -f <file>

# Joint recorder
ros2 run baxter_examples joint_recorder -f <file> -t <duration>

# Head wobbler
ros2 run baxter_examples head_wobbler

# Gripper cuff control
ros2 run baxter_examples gripper_cuff_control
```

---

## Packages

| Package | Purpose |
|---|---|
| `src/baxter_bringup` | Unified ROS 2 launch bringup (`robot.launch.py`) and stack config (`config/robot.yaml`) |
| `src/baxter_teleop` | Cartesian teleoperation (VR, keyboard, cuff, policy plan execution, self-collision guard) |
| `src/baxter_ros2_control` | `ros2_control` hardware interface bridging Baxter topics to standard controllers |
| `src/baxter_moveit_config` | MoveIt2 configuration and launch files |
| `src/baxter_mujoco` | Standalone MuJoCo simulation with ROS 2 topic bridge |
| `src/baxter_interface` | Python SDK (limbs, grippers, head, cameras, digital/analog I/O) |
| `src/baxter_tools` | CLI utilities (`enable_robot`, `tuck_arms`, `camera_control`, `smoke_test`) |
| `src/baxter_examples` | Example scripts ported from the original SDK |
| `src/baxter_common`, `src/baxter_description`, `src/rethink_ee_description` | Message definitions, URDFs, and end-effector descriptions |

---

## Ecosystem

| Repository | Purpose |
|---|---|
| [baxter-zenoh](https://github.com/RethoughtRobotics/baxter-zenoh) | Dockerized ROS 1 to ROS 2 Zenoh bridge (`jazzy`, `kilted`) and 1 kHz torque executor |
| [SawyerSDK](https://github.com/RethoughtRobotics/SawyerSDK) | Matching ROS 2 SDK (`sawyer_ros2_control`, `sawyer_teleop`, `sawyer_bringup`) for Sawyer |
| [RethoughtAI](https://github.com/RethoughtRobotics/RethoughtAI) | Recording, LeRobot v3 export, offline/live policy training (Multi-Task DiT, SmolVLA), and deployment |
| [ros2_inpaint](https://github.com/RethoughtRobotics/ros2_inpaint) | Real-time SAM3 + LaMa object/operator removal for ROS 2 camera streams |
| [libsurvive_ros2](https://github.com/RethoughtRobotics/libsurvive_ros2) | Steam-free Vive tracker/controller driver for ROS 2 |

---

## Original ROS 1 SDK

This is a ROS 2 port of Rethink Robotics' Baxter SDK. Baxter itself still runs ROS 1 onboard. The
[Baxter Bridge](https://github.com/RethoughtRobotics/baxter-zenoh) is the only place ROS 1 appears,
inside its container, so nothing here needs ROS 1 installed. To compare a port with the original:

| ROS 1 original | Ported here as |
|---|---|
| [baxter_interface](https://github.com/RethinkRobotics/baxter_interface) | `src/baxter_interface` |
| [baxter_tools](https://github.com/RethinkRobotics/baxter_tools) | `src/baxter_tools` |
| [baxter_examples](https://github.com/RethinkRobotics/baxter_examples) | `src/baxter_examples` |
| [baxter_common](https://github.com/RethinkRobotics/baxter_common) (messages, description) | `src/baxter_common`, `src/baxter_description`, `src/rethink_ee_description` |

---

## FAQ

<details>
<summary><b>MoveIt can't connect to the robot</b></summary>

Make sure the Baxter Bridge is running and you have sourced the workspace:

```bash
source install/setup.bash
ros2 topic echo /robot/joint_states
```

If no messages appear, check the bridge first.

</details>

<details>
<summary><b>Robot won't enable</b></summary>

The robot must be in a safe state (e-stop released, no faults). Check the head display for error indicators, then:

```bash
ros2 run baxter_tools enable_robot -e
```

</details>

<details>
<summary><b>Building the docs</b></summary>

```bash
sphinx-build -b html docs docs/_build/html
xdg-open docs/_build/html/index.html
```

</details>
