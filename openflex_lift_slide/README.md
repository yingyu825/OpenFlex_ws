# Lift Slide Module

A ROS 2 package suite for controlling a CANopen-based linear lift/slide mechanism. The system provides hardware interfacing via ros2_control, custom controllers, an RViz GUI panel, and URDF description files.

---

## Package Overview

| Package | Description |
|---------|-------------|
| `lift_slide_bringup` | Launch files and configuration to bring up the full system |
| `lift_slide_description` | URDF/Xacro model, meshes, and visualization launch |
| `lift_slide_driver` | ros2_control hardware interface and custom controllers |
| `lift_slide_msgs` | Custom ROS 2 message and service definitions |
| `lift_slide_panel` | RViz2 Qt panel plugin for manual control |

---

## 1. lift_slide_bringup

Top-level bringup package that launches the complete lift-slide system including robot_state_publisher, controller_manager, all controllers, and optionally RViz.

### Launch

```bash
# Simulation mode (default)
ros2 launch lift_slide_bringup lift_slide_bringup.launch.py

# Real hardware
ros2 launch lift_slide_bringup lift_slide_bringup.launch.py use_fake_hardware:=false can_interface:=can3 node_id:=16
```

### Key Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `use_fake_hardware` | `true` | Enable simulation mode |
| `can_interface` | `can3` | SocketCAN interface name |
| `node_id` | `16` | CANopen node ID |
| `min_height` | `-0.650` | Minimum travel position (m) |
| `max_height` | `0.300` | Maximum travel position (m) |
| `max_velocity_mps` | `0.10` | Maximum velocity (m/s) |
| `start_rviz` | `true` | Launch RViz with panel |
| `homing_method` | `27` | CANopen homing method (CiA402 6098h) |
| `invert_command` | `true` | Invert command direction |
| `invert_feedback` | `true` | Invert feedback direction |

### Controllers Spawned

- `joint_state_broadcaster` - Standard joint state broadcaster
- `lift_velocity_controller` - Velocity command forwarding (spawned inactive)
- `lift_position_controller` - Position command forwarding (spawned inactive)
- `lift_manual_position_controller` - Manual step/jog position controller (active)
- `lift_state_controller` - Status bridge between hardware interface and ROS topics/services

### Configuration

Default parameters are in `config/ros2_controllers.yaml`. The launch file reads defaults from this file and allows overriding via launch arguments.

---

## 2. lift_slide_description

URDF/Xacro description package for the lift-slide mechanism.

### Contents

- `urdf/lift_slide_module.urdf.xacro` - Main robot model
- `urdf/lift_slide_ros2_control.urdf.xacro` - ros2_control hardware configuration macro
- `meshes/` - STL mesh files (lift_link, plate_link, chest_link, left/right_link0_base)
- `rviz/display.rviz` - RViz configuration for visualization

### Links and Joints

| Link | Description |
|------|-------------|
| `lift_base_link` | Fixed base column |
| `lift_carriage_link` | Moving carriage/plate |
| `chest_link` | Chest enclosure (fixed to carriage) |
| `left_link0_base` | Left arm mount point (fixed to carriage) |
| `right_link0_base` | Right arm mount point (fixed to carriage) |

| Joint | Type | Axis | Limits |
|-------|------|------|--------|
| `lift_joint` | prismatic | Z | -0.650 to 0.300 m |
| `chest_joint` | fixed | - | - |
| `left_joint0_base` | fixed | - | - |
| `right_joint0_base` | fixed | - | - |

### Launch (Visualization Only)

```bash
ros2 launch lift_slide_description display.launch.py
```

Arguments: `use_joint_state_gui` (default: true), `start_rviz` (default: true), `min_height`, `max_height`.

### TF Frames Published

`lift_base_link` -> `lift_carriage_link` -> `chest_link`, `left_link0_base`, `right_link0_base`

---

## 3. lift_slide_driver

ros2_control hardware interface and custom controller plugins for the lift-slide mechanism.

### Hardware Interface Plugin

**Plugin name:** `lift_slide_driver/LiftSlideHardwareInterface`  
**Type:** `hardware_interface::SystemInterface`

Communicates with a CANopen servo drive over SocketCAN. Supports:
- CiA402 state machine management (enable, disable, fault reset, quick stop)
- Velocity mode (mode 3) and Position mode (mode 1)
- Homing mode (mode 6) with configurable DI mapping
- Async feedback polling thread
- Position calibration save/load
- Limit switch monitoring (upper/lower/home via digital inputs)

**Command interfaces:** `velocity`, `position` (for lift_joint)  
**State interfaces:** `position`, `velocity` (for lift_joint)  
**Extended state interfaces:** `cia402_state`, `statusword`, `is_enabled`, `is_fault`, `is_target_reached`, `mode_of_operation`, `homing_state`, `homing_detail`, `homing_complete`, `is_homing`, `upper_limit_switch`, `home_switch`, `lower_limit_switch`, `limit_switch_valid`, `digital_inputs_raw`, `physical_position`, `profile_speed_mps`, `profile_accel_mps2`, `profile_decel_mps2`, `drive_enabled`, `quick_stop_active`  
**Extended command interfaces:** `enable_cmd`, `quick_stop_cmd`, `reset_fault_cmd`, `full_reset_cmd`, `homing_cmd`, `set_mode_cmd`, `profile_speed_cmd`, `accel_time_cmd`, `decel_time_cmd`, `hold_position_cmd`

### Controller Plugins

| Plugin Name | Description |
|-------------|-------------|
| `lift_slide_driver/ParamForwardingVelocityController` | Subscribes to velocity commands and forwards to hardware interface |
| `lift_slide_driver/ParamForwardingPositionController` | Subscribes to position commands and forwards to hardware interface |
| `lift_slide_driver/LiftSlideStateController` | Bridges hardware state to ROS topics/services |
| `lift_slide_driver/LiftSlideManualPositionController` | Handles step moves and continuous jog with acceleration profiling |

### Topics Published (by LiftSlideStateController)

| Topic | Type | Description |
|-------|------|-------------|
| `/lift_slide_driver/motor_status` | `lift_slide_msgs/MotorStatus` | Consolidated motor status (~20 Hz) |
| `/lift_slide_driver/homing_state` | `std_msgs/String` | Homing state changes |
| `/lift_slide_driver/limit_switch_state` | `std_msgs/String` | Limit switch state changes |

### Topics Subscribed (by LiftSlideStateController)

| Topic | Type | Description |
|-------|------|-------------|
| `~/profile_speed_cmd` | `std_msgs/Float64` | Profile speed setting |
| `/lift_state_controller/profile_speed_cmd` | `std_msgs/Float64` | Profile speed (panel compatibility) |

### Topics Subscribed (by LiftSlideManualPositionController)

| Topic | Type | Description |
|-------|------|-------------|
| `~/step_command` | `std_msgs/Float64MultiArray` | Step command [direction, step_m, speed_mps] |
| `~/jog_command` | `std_msgs/Float64` | Jog command (speed_mps, 0 to stop, sign for direction) |

### Services (by LiftSlideStateController)

| Service | Type | Description |
|---------|------|-------------|
| `/lift_slide_driver/start_homing` | `std_srvs/Trigger` | Start homing sequence |
| `/lift_slide_driver/return_home` | `std_srvs/Trigger` | Return to home position |
| `/lift_slide_driver/enable` | `std_srvs/Trigger` | Enable drive |
| `/lift_slide_driver/quick_stop` | `std_srvs/Trigger` | Emergency quick stop |
| `/lift_slide_driver/hold_position` | `std_srvs/Trigger` | Hold current position |

### Prerequisites

- Linux with SocketCAN support
- CAN interface configured and up (e.g., `sudo ip link set can3 up type can bitrate 500000`)

---

## 4. lift_slide_msgs

Custom ROS 2 interface definitions.

### Messages

**`MotorStatus.msg`** - Consolidated motor status containing:
- Motion feedback: position_m, velocity_mps, physical_position_m
- CiA402 state: statusword, cia402_state, mode_of_operation, is_enabled, is_fault, is_target_reached, is_homing
- Digital inputs: digital_inputs_raw, upper_limit_switch, home_switch, lower_limit_switch, limit_switch_valid
- Homing: homing_complete, homing_state
- Profile parameters: profile_speed_mps, profile_accel_mps2, profile_decel_mps2

### Services

**`ManualStep.srv`**
- Request: `direction` (int8: 1=UP, -1=DOWN), `step_m` (float64), `speed_mps` (float64)
- Response: `success` (bool), `message` (string)

**`ManualJogStart.srv`**
- Request: `direction` (int8: 1=UP, -1=DOWN), `speed_mps` (float64)
- Response: `success` (bool), `message` (string)

---

## 5. lift_slide_panel

An RViz2 panel plugin (Qt5) for manual control of the lift-slide mechanism.

**Plugin name:** `lift_slide_panel/LiftPanel`  
**Base class:** `rviz_common::Panel`

### Features

- Real-time position display with graphical bar (zero-centered, blue=positive, orange=negative)
- Drive enable/disable control
- Homing: set zero and return home
- Manual movement: up/down buttons with short-press (step) and long-press (jog) support
- Speed slider for profile velocity adjustment
- Step size slider for position step control
- Limit switch status indicators (upper/lower/home lamps)
- Emergency stop button
- Communication and drive status indicators

### Topics Subscribed

| Topic | Type |
|-------|------|
| `/lift_slide_driver/motor_status` | `lift_slide_msgs/MotorStatus` |
| `/lift_slide_driver/homing_state` | `std_msgs/String` |
| `/lift_slide_driver/limit_switch_state` | `std_msgs/String` |

### Topics Published

| Topic | Type |
|-------|------|
| `/lift_position_controller/commands` | `std_msgs/Float64MultiArray` |
| `/lift_state_controller/profile_speed_cmd` | `std_msgs/Float64` |
| `/lift_manual_position_controller/step_command` | `std_msgs/Float64MultiArray` |
| `/lift_manual_position_controller/jog_command` | `std_msgs/Float64` |

### Services Called

| Service | Type |
|---------|------|
| `/lift_slide_driver/start_homing` | `std_srvs/Trigger` |
| `/lift_slide_driver/return_home` | `std_srvs/Trigger` |
| `/lift_slide_driver/enable` | `std_srvs/Trigger` |
| `/lift_slide_driver/quick_stop` | `std_srvs/Trigger` |

### Usage

The panel loads automatically in RViz when using the bringup launch file. It can also be manually added in RViz via Panels -> Add New Panel -> lift_slide_panel/LiftPanel.

---

## Build

```bash
cd /path/to/openflex_ws
colcon build --packages-select lift_slide_msgs lift_slide_description lift_slide_driver lift_slide_panel lift_slide_bringup
source install/setup.bash
```

## Prerequisites

- ROS 2 (tested with Humble/Iron)
- ros2_control and ros2_controllers
- Qt5 (for panel)
- SocketCAN (for real hardware)
- xacro

## License

Apache-2.0
