# 硬件与传感器适配层

本层负责把真实硬件和 ROS 2 计算图连接起来，包括舵轮底盘电机硬件接口和 Livox MID-360 雷达驱动。

## 包清单

- `swerve_hardware`: ros2_control `SystemInterface`，管理 4 个 RS06 转向电机和 4 个 UM 轮毂一体机。
- `livox_ros_driver2`: Livox 3D LiDAR ROS 2 驱动，提供 MID-360 点云和 IMU 数据输入。

## 职责边界

本层只做设备通信、协议解析、状态/命令转换和传感器数据发布。运动学解算、里程计融合、建图定位和导航策略不放在本层。

## 关键硬件约定

- RS06 转向电机：CAN5，扩展帧，位置命令。
- UM 轮毂一体机：CAN4，CANopen CiA402 Profile Velocity 模式。
- UM 编码器默认 21 位单圈绝对值，`um_position_resolution=2097152`。
- UM TPDO1 发布实际速度 `6069h` 和实际位置 `6063h`。
- MID-360 数据由 `livox_ros_driver2` 提供给建图定位层。

