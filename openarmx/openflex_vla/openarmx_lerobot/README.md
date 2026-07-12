# openarmx_lerobot

Combined launch package for the OpenArmX VLA (Vision-Language-Action) data collection and teleoperation system.

## Overview

This package provides high-level launch files that orchestrate the entire OpenFlex whole-body system for VLA data recording. It brings up the integrated robot hardware, LiDAR SLAM, cameras, and VR teleoperation in a coordinated sequence.

## Launch Files

### `wholebody_vla_record.launch.py`

One-click launch for the full VLA data collection pipeline:

1. Integrated robot hardware (chassis + dual arms + lift + head)
2. Livox MID-360 LiDAR driver
3. FAST-LIO2 SLAM (odometry mode)
4. Camera publishers (D405 x2 + D435i + D435)
5. Optional VR teleoperation (prefer separate launch)
6. Optional ICP map localization

### `wholebody_vr_teleop.launch.py`

Standalone VR teleoperation launch, designed to be started/stopped independently of the hardware stack. Includes arm IK teleop, joystick chassis control, button lift control, and head tracking.

### `camera_publisher.launch.py`

Launches Intel RealSense cameras with unified topic mapping:
- `cam_left` / `cam_right`: D405 (wrist cameras, 424x240@15fps default)
- `cam_head`: D435i (head camera, 640x480@15fps default)
- `cam_base`: D435 (base camera, 424x240@15fps default)

Publishes both raw and JPEG-compressed image topics via `image_transport`.

### `openarmx_lerobot.launch.py`

Legacy launch that starts the bimanual robot bringup, Pico pose bridge, and VR teleop in one step (arm-only, no chassis/lift/head).

## Usage

```bash
# Build
cd ~/openflex_all/openflex_ws
colcon build --packages-select openarmx_lerobot

# Full whole-body VLA recording system
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py

# With simulated hardware (no real CAN)
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py use_fake_hardware:=true

# Without RViz
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py use_rviz:=false

# Standalone VR teleop (separate terminal)
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py

# Cameras only
ros2 launch openarmx_lerobot camera_publisher.launch.py
```

## Key Parameters (wholebody_vla_record)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `use_fake_hardware` | `false` | Use simulated hardware |
| `use_rviz` | `true` | Launch RViz visualization |
| `enable_slam` | `true` | Enable FAST-LIO2 SLAM |
| `chassis_steering_can` | `can5` | Chassis steering CAN interface |
| `chassis_driving_can` | `can4` | Chassis driving CAN interface |
| `left_arm_can` | `can1` | Left arm CAN interface |
| `right_arm_can` | `can0` | Right arm CAN interface |
| `lift_can` | `can3` | Lift CAN interface |
| `head_can` | `can2` | Head CAN interface |
| `pcd_path` | (empty) | PCD map for ICP localization |
| `map_yaml` | (empty) | 2D map YAML for map server |
| `initial_pose` | (empty) | ICP initial pose [x,y,z,roll,pitch,yaw] |

## Dependencies

- `openarmx_integrated_bringup`
- `openflex_vr_bridge`
- `openarmx_teleop_vr`
- `realsense2_camera`
- `image_transport` / `compressed_image_transport`
- `fast_livo` (FAST-LIO2)
- `livox_ros_driver2`
- `icp_registration` (optional map localization)
- `nav2_map_server` / `nav2_lifecycle_manager` (optional)

## License

CC-BY-NC-SA-4.0
