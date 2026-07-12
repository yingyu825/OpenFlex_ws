# lerobot_teleoperator_openflex_leader_ros2

通过 ROS 2 话题捕获 OpenFlex VR 遥操作动作的 LeRobot 遥操作器插件。

## 概述

本包实现了 LeRobot `Teleoperator` 接口（`OpenFlexLeaderRos2`），用于在 VLA 数据采集过程中捕获全身遥操作数据。它订阅 VR 遥操节点发布的所有指令话题，记录与 follower 动作空间匹配的动作标签。

## 主要功能

- 从 forward position controller 话题捕获双臂指令
- 捕获头部（偏航 + 俯仰）指令
- 捕获升降台速度指令
- 从 `/cmd_vel` 捕获底盘速度并利用里程计转换为位姿/轨迹标签
- 基于 VR 握把的人类干预检测（用于 HIL-SERL）
- 可配置的活跃性要求 — 拒绝记录过期/缺失的数据流
- Episode 相对里程计，确保底盘动作标签一致性

## 订阅话题

| 话题 | 类型 | 描述 |
|------|------|------|
| `/left_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 左臂指令流 |
| `/right_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 右臂指令流 |
| `/head_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 头部指令流 |
| `/velocity_controller/commands` | `std_msgs/Float64MultiArray` | 升降台指令流 |
| `/cmd_vel` | `geometry_msgs/Twist` | VR 摇杆底盘速度指令 |
| `/fastlio2/lio_odom` | `nav_msgs/Odometry` | 用于位姿/轨迹标签生成的里程计 |
| `/joint_states` | `sensor_msgs/JointState` | 备用关节位置 |
| `/pico_left_controller/grip` | `std_msgs/Float32` | 左手 VR 握把值 |
| `/pico_right_controller/grip` | `std_msgs/Float32` | 右手 VR 握把值 |

## 配置

注册为 LeRobot 遥操作器类型：`openflex_leader_ros2`

`OpenFlexLeaderRos2Config` 中的关键配置项：

- `ros2.enable_base/head/lift`：启用相应子系统的动作标签捕获。
- `ros2.base_action_mode`：`pose` | `trajectory` | `twist`
- `ros2.base_trajectory_points`：未来路径点数量（默认 8）。
- `ros2.base_trajectory_dt`：轨迹点之间的时间步长（默认 0.2s）。
- `ros2.base_path_coordinate_mode`：`episode_local` | `base_delta`
- `ros2.require_live_commands`：指令流缺失/过期时拒绝录制。
- `ros2.command_timeout_s`：指令消息的最大允许延迟（默认 1.0s）。

## 使用方法

```bash
# 编译
cd ~/openflex_all/openflex_ws
colcon build --packages-select lerobot_teleoperator_openflex_leader_ros2

# 作为 --teleop.type 在 lerobot-record 中使用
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

## 前置条件

- ROS 2（Humble 或更高版本）
- 已安装 LeRobot 框架
- VR 遥操系统运行中（发布手臂/头部/升降台/cmd_vel 指令）
- Pico Pose Bridge 运行中（提供 VR 手柄数据）
- FAST-LIO2 提供里程计（底盘启用 pose/trajectory 模式时需要）

## 许可证

CC-BY-NC-SA-4.0
