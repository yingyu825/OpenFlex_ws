# lerobot_robot_openflex_follower_ros2

LeRobot robot plugin that exposes the OpenFlex whole-body robot as a follower via ROS 2 topics.

## Overview

This package implements the LeRobot `Robot` interface (`OpenFlexFollowerRos2`) for the OpenFlex integrated robot. It subscribes to joint states and odometry, publishes joint position commands, and streams camera images — all through ROS 2, enabling the LeRobot framework to record demonstrations and replay/infer policies on real hardware.

## Key Features

- Bimanual arm control (left 8 DOF + right 8 DOF) via `forward_position_controller`
- Head control (yaw + pitch, 2 DOF) via `head_forward_position_controller`
- Lift control (1 DOF velocity) via `velocity_controller`
- Swerve-drive base control with multiple action modes: `pose`, `trajectory`, `twist`
- Episode-relative odometry from FAST-LIO2 SLAM
- ROS 2 camera integration (`Ros2Camera`) supporting compressed and raw image topics
- Action smoothing (EMA) for policy inference to reduce jitter
- Base replay gating to sequence arm/base actions during replay

## Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/joint_states` | `sensor_msgs/JointState` | All joint positions/velocities/efforts |
| `/fastlio2/lio_odom` | `nav_msgs/Odometry` | SLAM odometry (when `enable_base=true`) |
| `/cam_*/color/image/compressed` | `sensor_msgs/CompressedImage` | Camera RGB streams |
| `/cam_*/depth/image` | `sensor_msgs/Image` | Camera depth streams (optional) |

## Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/left_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Left arm joint position commands |
| `/right_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Right arm joint position commands |
| `/head_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Head yaw/pitch commands |
| `/velocity_controller/commands` | `std_msgs/Float64MultiArray` | Lift velocity command |
| `/vla/base_path` | `nav_msgs/Path` | Base trajectory for path tracking |
| `/cmd_vel` | `geometry_msgs/Twist` | Base velocity (legacy twist mode only) |

## Configuration

Registered as LeRobot robot type: `openflex_follower_ros2`

Key config fields in `OpenFlexFollowerRos2Config`:

- `skip_send_action` (default `True`): When true, only records observations without sending commands (for teleoperation recording mode).
- `relative_odom` (default `True`): Report odom in episode-local frame, reset each episode.
- `ros2.enable_base/head/lift`: Enable respective subsystems.
- `ros2.base_action_mode`: `pose` | `trajectory` | `twist`
- `ros2.base_path_coordinate_mode`: `episode_local` | `base_delta`
- `cameras`: Dict of `Ros2CameraConfig` instances for wrist/head/base cameras.

## Usage

```bash
# Build
cd ~/openflex_all/openflex_ws
colcon build --packages-select lerobot_robot_openflex_follower_ros2

# Use with lerobot-record (teleoperation recording)
lerobot-record \
  --robot.type=openflex_follower_ros2 \
  --robot.skip_send_action=true \
  --robot.ros2.enable_base=true \
  --robot.ros2.enable_head=true \
  --robot.ros2.enable_lift=true \
  --teleop.type=openflex_leader_ros2 \
  --dataset.repo_id=YOUR_NAME/dataset_name

# Use with lerobot-replay (policy replay)
lerobot-replay \
  --robot.type=openflex_follower_ros2 \
  --robot.skip_send_action=false \
  --robot.ros2.enable_base=true \
  --robot.ros2.enable_head=true \
  --robot.ros2.enable_lift=true \
  --dataset.repo_id=YOUR_NAME/dataset_name \
  --dataset.episode=0
```

## Prerequisites

- ROS 2 (Humble or later)
- LeRobot framework installed (with plugin discovery)
- OpenFlex integrated robot hardware running (`openarmx_integrated_bringup`)
- Camera publishers running (`camera_publisher.launch.py`)
- FAST-LIO2 for base odometry (when `enable_base=true`)

## License

CC-BY-NC-SA-4.0
