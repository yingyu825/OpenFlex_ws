# openarmx_teleop_vr

VR teleoperation package for OpenArmX bimanual robot using Pinocchio IK solver.

## Overview

This package provides a ROS 2 node that enables VR-based teleoperation of the OpenArmX bimanual robot. It receives pose data from VR controllers (Pico), solves inverse kinematics using Pinocchio, and publishes joint position commands with per-joint safety limits.

## Key Features

- Relative VR teleoperation (position deltas from controller motion)
- Pinocchio-based inverse kinematics solver
- Per-joint step limiting for safe motion (configurable per motor type)
- Smart threshold strategy: small errors pass through directly, large errors are rate-limited
- Gripper control via trigger buttons
- Button A toggle for return-to-home mode
- Configurable axis mapping and orientation matrices for VR-to-robot frame transformation

## Usage

### Build

```bash
cd ~/openflex_ws
colcon build --packages-select openarmx_teleop_vr
source install/setup.bash
```

### Launch

```bash
# Default configuration
ros2 launch openarmx_teleop_vr teleop_vr.launch.py

# Custom URDF path
ros2 launch openarmx_teleop_vr teleop_vr.launch.py \
  urdf_path:=/path/to/robot.urdf

# Adjust control rate
ros2 launch openarmx_teleop_vr teleop_vr.launch.py control_rate:=200.0
```

### Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `config_file` | `config/teleop_params.yaml` | Parameter configuration file |
| `urdf_path` | `openarmx_description/.../openarmx_robot.urdf` | Robot URDF path |
| `control_rate` | `100.0` | Control loop frequency (Hz) |
| `grip_threshold` | `0.5` | Grip activation threshold |
| `resync_threshold_deg` | `5.0` | Resync threshold in degrees |
| `ik_iterations` | `3` | IK solver iterations per cycle |
| `max_step_deg_joint1_2` | `8.0` | Max step for joints 1-2 (RS04 motors) |
| `max_step_deg_joint3_4` | `5.0` | Max step for joints 3-4 (RS03 motors) |
| `max_step_deg_joint5_7` | `5.0` | Max step for joints 5-7 (RS00 motors) |
| `home_step_deg` | `8.0` | Step size for return-to-home mode |

## Topics

### Subscribed

| Topic | Type | Description |
|-------|------|-------------|
| `/pico_left_controller/pose` | `geometry_msgs/PoseStamped` | Left VR controller pose |
| `/pico_right_controller/pose` | `geometry_msgs/PoseStamped` | Right VR controller pose |
| `/pico_left_controller/grip` | `std_msgs/Float32` | Left grip value (0-1) |
| `/pico_right_controller/grip` | `std_msgs/Float32` | Right grip value (0-1) |
| `/pico_left_controller/trigger` | `std_msgs/Float32` | Left trigger (controls gripper) |
| `/pico_right_controller/trigger` | `std_msgs/Float32` | Right trigger (controls gripper) |
| `/pico_right_controller/button_a` | `std_msgs/Bool` | Button A (toggle home mode) |
| `/joint_states` | `sensor_msgs/JointState` | Current joint positions |

### Published

| Topic | Type | Description |
|-------|------|-------------|
| `/left_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Left arm commands (7 joints + 1 gripper) |
| `/right_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Right arm commands (7 joints + 1 gripper) |

## Dependencies

- `rclpy`, `geometry_msgs`, `sensor_msgs`, `std_msgs`
- `openarmx_arm_driver` (Pinocchio teleop core)
- `openarmx_description` (URDF)

## Prerequisites

- OpenArmX robot running with `forward_position_controller` mode
- VR controller pose bridge publishing to the expected topics
- `openarmx_arm_driver` package with Pinocchio IK solver installed

## License

MIT
