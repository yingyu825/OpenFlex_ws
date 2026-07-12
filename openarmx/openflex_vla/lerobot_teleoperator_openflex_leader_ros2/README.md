# lerobot_teleoperator_openflex_leader_ros2

LeRobot teleoperator plugin that captures VR teleoperation actions from the OpenFlex system via ROS 2 topics.

## Overview

This package implements the LeRobot `Teleoperator` interface (`OpenFlexLeaderRos2`) for capturing full-body teleoperation data during VLA data collection. It subscribes to all command topics published by the VR teleop nodes to record action labels that match the follower's action space.

## Key Features

- Captures bimanual arm commands from forward position controller topics
- Captures head (yaw + pitch) commands
- Captures lift velocity commands
- Captures base velocity from `/cmd_vel` and converts to pose/trajectory labels using odometry
- VR grip-based human intervention detection (for HIL-SERL)
- Configurable liveness requirements — refuses to record stale/missing streams
- Episode-relative odometry for consistent base action labels

## Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/left_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Left arm command stream |
| `/right_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Right arm command stream |
| `/head_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | Head command stream |
| `/velocity_controller/commands` | `std_msgs/Float64MultiArray` | Lift command stream |
| `/cmd_vel` | `geometry_msgs/Twist` | Base velocity commands from VR joystick |
| `/fastlio2/lio_odom` | `nav_msgs/Odometry` | Odometry for pose/trajectory label generation |
| `/joint_states` | `sensor_msgs/JointState` | Fallback joint positions |
| `/pico_left_controller/grip` | `std_msgs/Float32` | Left VR grip value |
| `/pico_right_controller/grip` | `std_msgs/Float32` | Right VR grip value |

## Configuration

Registered as LeRobot teleoperator type: `openflex_leader_ros2`

Key config fields in `OpenFlexLeaderRos2Config`:

- `ros2.enable_base/head/lift`: Enable respective subsystems for action label capture.
- `ros2.base_action_mode`: `pose` | `trajectory` | `twist`
- `ros2.base_trajectory_points`: Number of future path points (default 8).
- `ros2.base_trajectory_dt`: Time step between trajectory points (default 0.2s).
- `ros2.base_path_coordinate_mode`: `episode_local` | `base_delta`
- `ros2.require_live_commands`: Refuse to record if command streams are missing/stale.
- `ros2.command_timeout_s`: Maximum allowed age for command messages (default 1.0s).

## Usage

```bash
# Build
cd ~/openflex_all/openflex_ws
colcon build --packages-select lerobot_teleoperator_openflex_leader_ros2

# Used as --teleop.type in lerobot-record
lerobot-record \
  --robot.type=openflex_follower_ros2 \
  --teleop.type=openflex_leader_ros2 \
  --teleop.ros2.enable_base=true \
  --teleop.ros2.enable_head=true \
  --teleop.ros2.enable_lift=true \
  --teleop.ros2.odom_topic=/fastlio2/lio_odom \
  --teleop.ros2.base_action_mode=pose \
  --dataset.repo_id=YOUR_NAME/dataset_name
```

## Prerequisites

- ROS 2 (Humble or later)
- LeRobot framework installed
- VR teleop system running (publishes arm/head/lift/cmd_vel commands)
- Pico Pose Bridge running (for VR controller data)
- FAST-LIO2 for odometry (when base is enabled with pose/trajectory mode)

## License

CC-BY-NC-SA-4.0
