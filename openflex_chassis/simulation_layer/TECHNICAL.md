# 仿真对接层技术说明

## 层级定位

仿真层原本属于底盘工程的一部分，但当前被拆分到独立工程：

```text
/home/openarmx/MID_360_nav/4D_4W_gazebo/src/swerve_gazebo
```

本层当前不移动该外部包，只记录对接规则，原因是用户说明当前项目已经替换驱动轮并修改驱动算法，所有内容以当前项目为主。

## 外部 `swerve_gazebo` 的功能

外部工程包含：

- Gazebo 世界：房间、障碍物、带底盘的世界文件。
- Gazebo 模型：`room`、`swerve_chassis`。
- Xacro/Gazebo 控制：仿真 ros2_control 或 Gazebo 插件描述。
- 启动文件：建图仿真、导航调参、障碍调参、房间仿真。
- 辅助脚本：等待 `/clock`、等待 TF、等待 Nav2 输入、导出 SDF、确保控制器启动。

## 与当前项目的同步原则

如果未来需要恢复仿真包，应遵循以下原则：

1. 当前 `base_model_interface_layer/swerve_description` 是机器人几何和关节命名基准。
2. 当前 `motion_control_layer/swerve_controller` 是舵轮运动学和控制逻辑基准。
3. 当前 `hardware_sensor_layer/swerve_hardware` 中的 UM 驱动约束应映射为仿真中的轮速、加速度和延迟限制。
4. 当前 `navigation_layer/nmpc_controller` 和 `swerve_navigation/config/nav2_params.yaml` 是导航调参基准。
5. 外部仿真工程中的旧驱动模型只能作为环境和启动流程参考，不能覆盖当前实车算法。

## 需要保持一致的关键参数

- 轮半径：0.075 m。
- 轴距：0.42 m。
- 轮距：0.52 m。
- 关节名：`fl/fr/bl/br_steering_joint` 和 `fl/fr/bl/br_wheel_joint`。
- TF 链：`map -> odom -> base_link -> mid360_link/livox_frame`。
- Nav2 障碍输入：仿真和实车都应尽量提供同等语义的 `/scan`，保证调参可迁移。

## 建议的后续改造

若将仿真重新纳入当前工程，建议新建 `simulation_layer/swerve_gazebo`，并从外部工程迁入世界、模型和脚本。迁入后需要逐项替换：

- 使用当前 URDF/Xacro 的几何和关节名。
- 使用当前舵轮控制器接口，不重新实现旧轮速算法。
- 将 Gazebo 轮胎/地面摩擦、速度上限和加速度上限调到接近 UM 轮毂一体机实车。
- 保留与 Nav2 实车相同的 costmap 和 NMPC 参数入口，只在仿真专用 YAML 中覆盖必要传感器噪声和 clock 设置。

