# openarmx_lerobot

OpenArmX VLA（视觉-语言-动作）数据采集与遥操作系统的组合启动包。

## 概述

本包提供高层启动文件，协调整个 OpenFlex 全身系统进行 VLA 数据录制。按顺序启动集成机器人硬件、LiDAR SLAM、相机和 VR 遥操作。

## 启动文件

### `wholebody_vla_record.launch.py`

全身 VLA 数据采集一键启动：

1. 集成机器人硬件（底盘 + 双臂 + 升降台 + 头部）
2. Livox MID-360 LiDAR 驱动
3. FAST-LIO2 SLAM（里程计模式）
4. 相机发布（D405 x2 + D435i + D435）
5. 可选 VR 遥操（推荐单独启动）
6. 可选 ICP 地图定位

### `wholebody_vr_teleop.launch.py`

独立 VR 遥操启动文件，设计为可独立于硬件栈启动/停止。包含手臂 IK 遥操、摇杆底盘控制、按钮升降控制和头部跟踪。

### `camera_publisher.launch.py`

启动 Intel RealSense 相机并统一话题映射：
- `cam_left` / `cam_right`：D405（腕部相机，默认 424x240@15fps）
- `cam_head`：D435i（头部相机，默认 640x480@15fps）
- `cam_base`：D435（底盘相机，默认 424x240@15fps）

通过 `image_transport` 同时发布原始和 JPEG 压缩图像话题。

### `openarmx_lerobot.launch.py`

旧版启动文件，一步启动双臂机器人 bringup、Pico 姿态桥接和 VR 遥操（仅手臂，不含底盘/升降台/头部）。

## 使用方法

```bash
# 编译
cd ~/openflex_all/openflex_ws
colcon build --packages-select openarmx_lerobot

# 全身 VLA 录制系统
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py

# 使用仿真硬件（无真实 CAN）
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py use_fake_hardware:=true

# 不启动 RViz
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py use_rviz:=false

# 独立 VR 遥操（另一个终端）
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py

# 仅启动相机
ros2 launch openarmx_lerobot camera_publisher.launch.py
```

## 关键参数（wholebody_vla_record）

| 参数 | 默认值 | 描述 |
|------|--------|------|
| `use_fake_hardware` | `false` | 使用仿真硬件 |
| `use_rviz` | `true` | 启动 RViz 可视化 |
| `enable_slam` | `true` | 启用 FAST-LIO2 SLAM |
| `chassis_steering_can` | `can5` | 底盘转向 CAN 接口 |
| `chassis_driving_can` | `can4` | 底盘驱动 CAN 接口 |
| `left_arm_can` | `can1` | 左臂 CAN 接口 |
| `right_arm_can` | `can0` | 右臂 CAN 接口 |
| `lift_can` | `can3` | 升降台 CAN 接口 |
| `head_can` | `can2` | 头部 CAN 接口 |
| `pcd_path` | （空） | ICP 定位用 PCD 地图 |
| `map_yaml` | （空） | 地图服务器用 2D 地图 YAML |
| `initial_pose` | （空） | ICP 初始位姿 [x,y,z,roll,pitch,yaw] |

## 依赖

- `openarmx_integrated_bringup`
- `openflex_vr_bridge`
- `openarmx_teleop_vr`
- `realsense2_camera`
- `image_transport` / `compressed_image_transport`
- `fast_livo`（FAST-LIO2）
- `livox_ros_driver2`
- `icp_registration`（可选地图定位）
- `nav2_map_server` / `nav2_lifecycle_manager`（可选）

## 许可证

CC-BY-NC-SA-4.0
