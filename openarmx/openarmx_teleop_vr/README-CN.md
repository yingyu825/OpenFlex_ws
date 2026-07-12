# openarmx_teleop_vr

基于 Pinocchio 逆运动学求解器的 OpenArmX 双臂 VR 遥操作包。

## 概述

本包提供一个 ROS 2 节点，实现基于 VR 的 OpenArmX 双臂机器人遥操作。接收 VR 手柄（Pico）的位姿数据，使用 Pinocchio 求解逆运动学，并以逐关节安全限制发布关节位置指令。

## 主要特性

- 相对 VR 遥操作（基于手柄运动的位置增量）
- 基于 Pinocchio 的逆运动学求解
- 逐关节步长限制确保运动安全（按电机类型可配置）
- 智能阈值策略：小误差直接通过，大误差限速
- 通过扳机键控制夹爪
- A 键切换回零模式
- 可配置的坐标轴映射和方向矩阵，实现 VR 到机器人坐标系变换

## 使用方法

### 编译

```bash
cd ~/openflex_ws
colcon build --packages-select openarmx_teleop_vr
source install/setup.bash
```

### 启动

```bash
# 默认配置
ros2 launch openarmx_teleop_vr teleop_vr.launch.py

# 自定义 URDF 路径
ros2 launch openarmx_teleop_vr teleop_vr.launch.py \
  urdf_path:=/path/to/robot.urdf

# 调整控制频率
ros2 launch openarmx_teleop_vr teleop_vr.launch.py control_rate:=200.0
```

### 启动参数

| 参数 | 默认值 | 描述 |
|------|--------|------|
| `config_file` | `config/teleop_params.yaml` | 参数配置文件 |
| `urdf_path` | `openarmx_description/.../openarmx_robot.urdf` | 机器人 URDF 路径 |
| `control_rate` | `100.0` | 控制循环频率（Hz） |
| `grip_threshold` | `0.5` | 抓取激活阈值 |
| `resync_threshold_deg` | `5.0` | 重新同步阈值（度） |
| `ik_iterations` | `3` | 每周期 IK 求解迭代次数 |
| `max_step_deg_joint1_2` | `8.0` | 关节 1-2 最大步长（RS04 电机） |
| `max_step_deg_joint3_4` | `5.0` | 关节 3-4 最大步长（RS03 电机） |
| `max_step_deg_joint5_7` | `5.0` | 关节 5-7 最大步长（RS00 电机） |
| `home_step_deg` | `8.0` | 回零模式步长 |

## 话题

### 订阅

| 话题 | 类型 | 描述 |
|------|------|------|
| `/pico_left_controller/pose` | `geometry_msgs/PoseStamped` | 左手柄位姿 |
| `/pico_right_controller/pose` | `geometry_msgs/PoseStamped` | 右手柄位姿 |
| `/pico_left_controller/grip` | `std_msgs/Float32` | 左手握力值（0-1） |
| `/pico_right_controller/grip` | `std_msgs/Float32` | 右手握力值（0-1） |
| `/pico_left_controller/trigger` | `std_msgs/Float32` | 左扳机（控制夹爪） |
| `/pico_right_controller/trigger` | `std_msgs/Float32` | 右扳机（控制夹爪） |
| `/pico_right_controller/button_a` | `std_msgs/Bool` | A 键（切换回零模式） |
| `/joint_states` | `sensor_msgs/JointState` | 当前关节位置 |

### 发布

| 话题 | 类型 | 描述 |
|------|------|------|
| `/left_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 左臂指令（7关节 + 1夹爪） |
| `/right_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 右臂指令（7关节 + 1夹爪） |

## 依赖

- `rclpy`、`geometry_msgs`、`sensor_msgs`、`std_msgs`
- `openarmx_arm_driver`（Pinocchio 遥操作核心）
- `openarmx_description`（URDF）

## 前置条件

- OpenArmX 机器人以 `forward_position_controller` 模式运行
- VR 手柄位姿桥接器正在发布到预期话题
- 已安装含 Pinocchio IK 求解器的 `openarmx_arm_driver` 包

## 许可证

MIT
