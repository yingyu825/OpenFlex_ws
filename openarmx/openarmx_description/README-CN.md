# openarmx_description

OpenArmX 机器人的 URDF/Xacro 描述包，包含模型网格文件、配置文件和可视化启动文件。

## 概述

本包提供 OpenArmX 的完整机器人模型定义，包括：

- 机械臂、机身、末端执行器（手爪）及 ros2_control 集成的 URDF/Xacro 文件
- 用于可视化和碰撞检测的 3D 网格文件（STL/DAE）
- 关节限位、运动学和惯性参数的 YAML 配置文件
- RViz 配置文件和可视化启动文件

## 包结构

```
urdf/
  arm/          - 机械臂 xacro 宏（openarmx_macro.xacro, openarmx_arm.xacro）
  body/         - 机身 xacro 宏
  ee/           - 末端执行器（手爪）xacro 宏
  robot/        - 顶层机器人 xacro（v10.urdf.xacro, openarmx_robot.xacro）
  ros2_control/ - ros2_control 硬件接口 xacro（单臂和双臂）
meshes/
  arm/v10/      - 机械臂各连杆的可视化（.dae/.stl）和碰撞网格
  body/v10/     - 机身碰撞网格
config/
  arm/v10/      - v10 机械臂的关节限位、运动学、惯性参数
  hand/         - 手爪关节限位、运动学、惯性参数
  body/v10/     - 机身运动学和惯性参数
rviz/           - RViz 显示配置（arm_only.rviz, bimanual.rviz）
launch/         - 可视化启动文件
```

## 使用方法

### 编译

```bash
cd ~/openflex_ws
colcon build --packages-select openarmx_description
source install/setup.bash
```

### 可视化机器人模型

```bash
# 单臂
ros2 launch openarmx_description display_openarmx.launch.py arm_type:=v10

# 双臂配置
ros2 launch openarmx_description display_openarmx.launch.py arm_type:=v10 bimanual:=true

# 不带末端执行器
ros2 launch openarmx_description display_openarmx.launch.py arm_type:=v10 ee_type:=none
```

### 启动参数

| 参数 | 默认值 | 描述 |
|------|--------|------|
| `arm_type` | （必需） | 机械臂型号（如 `v10`） |
| `ee_type` | `openarmx_hand` | 末端执行器类型（`openarmx_hand` 或 `none`） |
| `bimanual` | `false` | 是否使用双臂配置 |

## 发布的话题

使用 `display_openarmx.launch.py` 启动时：

| 话题 | 类型 | 描述 |
|------|------|------|
| `/robot_description` | `std_msgs/String` | URDF XML（来自 robot_state_publisher） |
| `/joint_states` | `sensor_msgs/JointState` | 来自 joint_state_publisher_gui |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | 机器人 TF 树 |

## 依赖

- `joint_state_publisher_gui`
- `xacro`
- `rviz2`
- `ros_gz`
- `realsense2_description`

## 许可证

CC-BY-NC-SA-4.0 - 成都长树机器人有限公司
