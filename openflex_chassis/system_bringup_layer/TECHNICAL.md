# 系统启动集成层技术说明

## 层级定位

系统启动集成层负责“把系统拉起来”。它读取基础模型层的 Xacro，加载硬件层的 ros2_control 插件，启动运控层控制器，并提供遥控、记录和监控脚本。

## `swerve_bringup`

### `swerve_drive.launch.py`

典型启动内容包括：

- 解析 `swerve_description` 中的 URDF/Xacro。
- 启动 `robot_state_publisher`。
- 启动 `controller_manager`。
- 加载 `joint_state_broadcaster`。
- 加载 `swerve_drive_controller`。
- 可通过参数选择实车硬件或 mock 硬件。

### 控制器配置

`controllers.yaml`、`controllers_mapping.yaml`、`controllers_navigation.yaml` 分别面向不同场景：

- 通用底盘控制。
- 建图模式。
- 导航模式。

主要参数：

- `update_rate`: controller_manager 更新频率，当前为 100 Hz。
- `wheel_radius`: 0.075 m。
- 四个模块位置：与 URDF 一致。
- 转向限位：默认 `[-1.5708, 1.5708] rad`。
- `cmd_vel_timeout`: 速度命令超时保护。
- `max_wheel_speed`、`wheel_accel_limit`: 轮速和轮速变化率限制。
- `enable_odom_tf`: 导航模式下通常关闭，由定位链路发布 TF。

### 遥控和辅助脚本

- `swerve_teleop.py`: 底盘手动遥控。
- `record_joints.py`: 记录关节状态。
- `plot_joints.py`: 绘制关节记录。
- `vr_teleop_node.py`、`vr_monitor.py`、`vr_lift_control_node.py`: VR 控制和监控。
- `waist_chassis_control_node.py`: 腰部与底盘联动控制。

## 本项目集成策略

本层不直接包含核心算法，是为了避免启动文件变成业务逻辑堆积点：

- 如果需要修改电机协议，进入 `hardware_sensor_layer/swerve_hardware`。
- 如果需要修改舵轮运动学，进入 `motion_control_layer/swerve_controller`。
- 如果需要修改建图定位，进入 `mapping_localization_layer`。
- 如果需要修改 Nav2 或 NMPC 参数，进入 `navigation_layer`。

这种分层能让启动入口保持稳定，同时降低跨层修改的风险。

