# openarmx_description

URDF/Xacro description package for the OpenArmX robot arm, including meshes, configuration files, and visualization launch files.

## Overview

This package provides the complete robot model definition for OpenArmX, including:

- URDF/Xacro files for arm, body, end-effector (hand), and ros2_control integration
- 3D mesh files (STL/DAE) for visual and collision geometry
- Configuration YAML files for joint limits, kinematics, and inertials
- RViz configuration files and a visualization launch file

## Package Structure

```
urdf/
  arm/          - Arm xacro macros (openarmx_macro.xacro, openarmx_arm.xacro)
  body/         - Body xacro macros
  ee/           - End-effector (hand) xacro macros
  robot/        - Top-level robot xacro (v10.urdf.xacro, openarmx_robot.xacro)
  ros2_control/ - ros2_control hardware interface xacro (single and bimanual)
meshes/
  arm/v10/      - Visual (.dae/.stl) and collision meshes for arm links
  body/v10/     - Body collision meshes
config/
  arm/v10/      - Joint limits, kinematics, inertials for v10 arm
  hand/         - Hand joint limits, kinematics, inertials
  body/v10/     - Body kinematics and inertials
rviz/           - RViz display configs (arm_only.rviz, bimanual.rviz)
launch/         - Visualization launch file
```

## Usage

### Build

```bash
cd ~/openflex_ws
colcon build --packages-select openarmx_description
source install/setup.bash
```

### Visualize the Robot Model

```bash
# Single arm
ros2 launch openarmx_description display_openarmx.launch.py arm_type:=v10

# Bimanual configuration
ros2 launch openarmx_description display_openarmx.launch.py arm_type:=v10 bimanual:=true

# Without end-effector
ros2 launch openarmx_description display_openarmx.launch.py arm_type:=v10 ee_type:=none
```

### Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `arm_type` | (required) | Arm variant (e.g., `v10`) |
| `ee_type` | `openarmx_hand` | End-effector type (`openarmx_hand` or `none`) |
| `bimanual` | `false` | Use bimanual (dual-arm) configuration |

## Topics Published

When launched with `display_openarmx.launch.py`:

| Topic | Type | Description |
|-------|------|-------------|
| `/robot_description` | `std_msgs/String` | URDF XML (from robot_state_publisher) |
| `/joint_states` | `sensor_msgs/JointState` | From joint_state_publisher_gui |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | Robot TF tree |

## Dependencies

- `joint_state_publisher_gui`
- `xacro`
- `rviz2`
- `ros_gz`
- `realsense2_description`

## License

CC-BY-NC-SA-4.0 - Chengdu Changshu Robot Co., Ltd.
