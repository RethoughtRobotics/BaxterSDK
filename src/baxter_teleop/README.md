# baxter_teleop

Cartesian teleoperation and policy execution runtime for Baxter arms.

## Architecture

The runtime maps cartesian targets or plans to joint commands through bounded differential inverse kinematics and a Pinocchio self-collision guard:

- `teleop.py`: main control loop (`Teleop`) and ROS 2 node setup.
- `cli.py`: CLI entry point (`ros2 run baxter_teleop baxter_teleop`).
- `settings.py`: loads `config/teleop.yaml` (arm physics) and `config/vr.yaml` (VR/policy defaults).
- `kinematics.py`: Pinocchio arm chain, forward kinematics, and TCP offset resolution.
- `differential_ik.py`: `BoundedLeastSquaresIK` with hard joint position and velocity bounds plus null-space posture regularization.
- `servo.py`: cartesian pose-to-twist servo shared across inputs.
- `safety.py`: `RobotCollisionGuard` (Pinocchio self-collision velocity damper and hard stop) and command limits.
- `inputs/`: command sources (`keyboard.py`, `vr.py`, `cuff.py`, `plan.py`).
- `outputs/`: joint outputs (`raw_position.py` with `setpoint.py` jerk-limited Ruckig generator, `velocity.py`, `replay_stream.py`).
- `replay.py` and `tcp_ik.py`: trajectory data structure and path IK helpers shared by replay and policy plan execution.

## Configuration

- `config/teleop.yaml`: arm physics, default output (`raw_id`), `joint_accel_scale`, joint position/velocity/acceleration limits, and TCP offset mode.
- `config/vr.yaml`: VR gains, linear/angular speed caps, `vr_config`, operator stance (`swap`), gripper mode, and `torque` policy correction toggle.
- `config/vr_axes_raw_id.yaml` and `config/vr_axes_policy.yaml`: signed axis permutation maps from controller anchor frame to robot base frame.

## Running with `baxter_bringup`

For VR teleop, kinesthetic teaching, or policy execution, prefer `baxter_bringup`:

```bash
source install/setup.bash
ros2 launch baxter_bringup robot.launch.py mode:=vr arm:=both
```

## Keyboard teleop

Keyboard teleop reads directly from the terminal and runs standalone:

```bash
source install/setup.bash
ros2 run baxter_teleop baxter_teleop --arm right --input keyboard
```

Controls:

- Translation and rotation keys move the TCP in the selected frame (`--frame base` default, or `--frame tool`).
- `[` / `]` decrease or increase gripper opening (`--gripper-step` sets step size).
- `G` calibrates the gripper.
- `H` moves the arm to the untuck pose.
- `ESC` quits.

## VR teleop

Requires the `libsurvive_ros2` driver publishing `/vive/{arm}/target` (`PoseStamped` in the anchor frame).

- Touch the trackpad (clutch) to engage motion; release to hold position.
- Press `A` to re-anchor controller axes to the current hand pose.
- Pull the trigger to close the gripper.
- Press `B` or `H` (or the arm navigator OK button) to move to the untuck pose.
- Squeeze the cuff at any time to reposition the arm by hand; cuff dash/circle buttons close/open the gripper.

## Policy mode

Policy execution uses the single `--policy` (plan) interface with optional `--torque` cuff corrections:

```bash
ros2 launch baxter_bringup robot.launch.py mode:=policy arm:=both
```

While running a policy plan, squeezing the cuff hands control to the robot-side torque loop so the operator can intervene smoothly, then resumes plan execution on release.

## Self-collision guard

`RobotCollisionGuard` uses Pinocchio collision geometry from `baxter_description` (including the head keep-out spheres and torso handle ring). It applies a smooth velocity damper starting at 8 cm clearance down to a 3.5 cm hard stop, while projecting motion away from obstacles when pulling back. Same-arm wrist-down links are exempt from each other so gripper self-proximity does not block grasping, while remaining checked against the torso, head, and opposite arm.
