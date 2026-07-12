# 导航层

本层负责 Nav2 配置、路径跟踪控制器、障碍物输入转换、安全门、GPS/重放辅助和导航监控工具。

## 包清单

- `swerve_navigation`: Nav2 启动、参数、行为树和导航辅助脚本。
- `nmpc_controller`: Nav2 controller 插件，基于 acados 的舵轮 NMPC 路径跟踪控制器。
- `pointcloud_to_laserscan`: 将 3D 点云转换为 2D LaserScan，供 Nav2 costmap 使用。

## 主要入口

- `swerve_navigation/launch/full_system.launch.py`
- `swerve_navigation/launch/mapping.launch.py`
- `swerve_navigation/launch/vla_replay.launch.py`
- `swerve_navigation/launch/vla_base_path_tracking.launch.py`

## 职责边界

导航层消费地图、定位和传感器障碍物输入，输出 `/cmd_vel`。它不直接驱动电机，也不维护底层 CAN 协议。

