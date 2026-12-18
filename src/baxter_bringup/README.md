# baxter_bringup

Unified ROS 2 launch bringup for Baxter teleoperation, kinesthetic teaching, and policy execution.

## Usage

```bash
source install/setup.bash

# Default: hand-guided demos and plan execution (both arms + cuff torque + cameras)
ros2 launch baxter_bringup robot.launch.py

# VR controller teleoperation
ros2 launch baxter_bringup robot.launch.py vr:=true

# Simulation (skips hardware cameras and bridge assumptions)
ros2 launch baxter_bringup robot.launch.py sim:=true
```

## Configuration split

Settings are split by ownership across three YAML files:

- `baxter_bringup/config/robot.yaml`: stack composition (`vr`, `arm`, `camera`, `camera_type`, `wrist_cameras`, `session`, `sim`).
- `baxter_teleop/config/vr.yaml`: VR, operator, and policy behavior (`vr_gain`, `vr_linear_speed`, `vr_angular_speed`, `vr_config`, `swap`, `no_gripper`, `binary_gripper`, `suppress_collision_avoidance`, `torque`).
- `baxter_teleop/config/teleop.yaml`: robot arm physics and joint limits (`output`, `servo_feedback`, `posture_gain`, `joint_accel_scale`, `joint_limits`, `tcp`).

Pass `config:=/path/to/custom.yaml` to override fields from a custom file, or override individual launch arguments on the command line (CLI arguments take precedence over YAML).

## Launch arguments

| Argument | Default (`robot.yaml` / `vr.yaml`) | Description |
|---|---|---|
| `config` | `""` | Optional custom YAML file overlaid on `robot.yaml` and `vr.yaml` |
| `vr` | `false` | `false` (default: cuff hand-guiding + plan execution) or `true` (VR controller teleop) |
| `arm` | `both` | `left`, `right`, or `both` |
| `sim` | `false` | Simulation mode (`true` disables hardware camera nodes) |
| `camera` | `auto` | Overhead camera (`auto`, `true`, `false`) |
| `camera_type` | `zed` | `zed` or `realsense` |
| `wrist_cameras` | `auto` | Wrist camera JPEG compression (`auto`, `true`, `false`) |
| `session` | `""` | Optional recording session name |
| `swap` | `false` | Operator stance (`false` facing Baxter, `true` beside Baxter) |
| `torque` | `true` | Enable cuff torque corrections in `policy` mode |
| `suppress_collision_avoidance` | `false` | Publish Baxter collision-avoidance suppression while running |
