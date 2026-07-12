# lerobot_robot_openflex_follower_ros2

通过 ROS 2 话题控制 OpenFlex 全身机器人的 LeRobot 机器人插件。

## 概述

本包实现了 LeRobot `Robot` 接口（`OpenFlexFollowerRos2`），将 OpenFlex 集成机器人暴露为 follower。它订阅关节状态和里程计，发布关节位置指令，并通过 ROS 2 流式传输相机图像，使 LeRobot 框架能够在真实硬件上录制示教数据和回放/推理策略。

## 主要功能

- 双臂控制（左 8 自由度 + 右 8 自由度），通过 `forward_position_controller`
- 头部控制（偏航 + 俯仰，2 自由度），通过 `head_forward_position_controller`
- 升降台控制（1 自由度速度），通过 `velocity_controller`
- 全向底盘控制，支持多种动作模式：`pose`、`trajectory`、`twist`
- 基于 FAST-LIO2 SLAM 的 episode 相对里程计
- ROS 2 相机集成（`Ros2Camera`），支持压缩和原始图像话题
- 策略推理时的动作平滑（EMA），减少抖动
- 回放时底盘门控，实现手臂/底盘动作的时序协调

## 订阅话题

| 话题 | 类型 | 描述 |
|------|------|------|
| `/joint_states` | `sensor_msgs/JointState` | 所有关节位置/速度/力矩 |
| `/fastlio2/lio_odom` | `nav_msgs/Odometry` | SLAM 里程计（`enable_base=true` 时） |
| `/cam_*/color/image/compressed` | `sensor_msgs/CompressedImage` | 相机 RGB 图像流 |
| `/cam_*/depth/image` | `sensor_msgs/Image` | 相机深度图像流（可选） |

## 发布话题

| 话题 | 类型 | 描述 |
|------|------|------|
| `/left_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 左臂关节位置指令 |
| `/right_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 右臂关节位置指令 |
| `/head_forward_position_controller/commands` | `std_msgs/Float64MultiArray` | 头部偏航/俯仰指令 |
| `/velocity_controller/commands` | `std_msgs/Float64MultiArray` | 升降台速度指令 |
| `/vla/base_path` | `nav_msgs/Path` | 底盘轨迹路径 |
| `/cmd_vel` | `geometry_msgs/Twist` | 底盘速度（仅 twist 模式） |

## 配置

注册为 LeRobot 机器人类型：`openflex_follower_ros2`

`OpenFlexFollowerRos2Config` 中的关键配置项：

- `skip_send_action`（默认 `True`）：为 true 时仅记录观测而不发送指令（遥操录制模式）。
- `relative_odom`（默认 `True`）：在 episode 局部坐标系中报告里程计，每个 episode 重置。
- `ros2.enable_base/head/lift`：启用相应子系统。
- `ros2.base_action_mode`：`pose` | `trajectory` | `twist`
- `ros2.base_path_coordinate_mode`：`episode_local` | `base_delta`
- `cameras`：`Ros2CameraConfig` 实例字典，配置腕部/头部/底盘相机。

## 使用方法

```bash
# 编译
cd ~/openflex_all/openflex_ws
colcon build --packages-select lerobot_robot_openflex_follower_ros2

# 配合 lerobot-record 使用（遥操录制）
lerobot-record \
  --robot.type=openflex_follower_ros2 \
  --robot.skip_send_action=true \
  --robot.ros2.enable_base=true \
  --robot.ros2.enable_head=true \
  --robot.ros2.enable_lift=true \
  --teleop.type=openflex_leader_ros2 \
  --dataset.repo_id=YOUR_NAME/dataset_name

# 配合 lerobot-replay 使用（策略回放）
lerobot-replay \
  --robot.type=openflex_follower_ros2 \
  --robot.skip_send_action=false \
  --robot.ros2.enable_base=true \
  --robot.ros2.enable_head=true \
  --robot.ros2.enable_lift=true \
  --dataset.repo_id=YOUR_NAME/dataset_name \
  --dataset.episode=0
```

## 前置条件

- ROS 2（Humble 或更高版本）
- 已安装 LeRobot 框架（含插件发现机制）
- OpenFlex 集成机器人硬件已启动（`openarmx_integrated_bringup`）
- 相机发布节点已启动（`camera_publisher.launch.py`）
- FAST-LIO2 提供底盘里程计（`enable_base=true` 时需要）

## 许可证

CC-BY-NC-SA-4.0
