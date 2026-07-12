# 基础模型与接口层技术说明

## 层级定位

基础模型与接口层是整个底盘工程的公共契约层。它把机械尺寸、关节命名、传感器坐标系和服务接口集中起来，避免运控、定位、导航、仿真各自维护一套重复定义。

## `swerve_description`

`swerve_description` 使用 Xacro 描述四转四驱舵轮底盘：

- 底盘主体：`base_link`，质量和惯量按矩形盒模型近似。
- 平面基准：`base_footprint`，通过固定关节挂到 `base_link` 下方。
- 四个舵轮模块：前左 `fl`、前右 `fr`、后左 `bl`、后右 `br`。
- 每个模块包含一个绕 Z 轴旋转的转向关节和一个绕 Y 轴旋转的连续轮关节。
- MID-360 安装在 `mid360_link`，固定到 `base_link` 前上方，并保留 `livox_frame`。
- D435 安装在 `d435_link`，同时提供 RealSense 常见的 `camera_link`、`camera_depth_frame`、`camera_color_frame`、`*_optical_frame` 命名。

### ros2_control 描述

`swerve_ros2_control.urdf.xacro` 定义 `swerve_drive_system`：

- 实车插件为 `swerve_hardware/SwerveDriveHardware`。
- 可通过 `use_mock` 切换到 `fake_components/GenericSystem`，便于无硬件调试。
- 转向电机使用位置命令接口，导出位置和速度状态。
- 驱动轮使用速度命令接口，导出位置和速度状态。
- 硬件参数包含转向 CAN、驱动 CAN、UM 编码器分辨率、轮半径、UM 最高转速、CAN watchdog、TPDO 周期和 RS06 转向限速。

### 本项目对模型的关键修改

本项目模型不是纯显示模型，而是直接服务实车控制：

- URDF 几何尺寸与 `swerve_controller` 的运动学参数保持一致，避免控制器和模型坐标不一致。
- 为 RS06 转向和 UM 轮毂一体机分别定义关节接口，匹配当前已替换的驱动轮方案。
- 保留 `use_gazebo` 参数但实车默认不启用，仿真工程独立维护。
- D435 同时保留物理安装帧和常见相机驱动帧，减少导航、RViz、RealSense 节点之间的 TF 适配成本。

## `interface`

`interface` 提供以下服务：

- `SaveMaps`: 保存地图路径，并可选择是否保存局部 patch。
- `SavePoses`: 保存关键帧或优化后的轨迹位姿。
- `RefineMap`: 触发 HBA 地图精修。
- `IsValid`: 通过整型状态码返回有效性判定。
- `Relocalize`: 以 PCD 地图路径和初始 6DoF 位姿触发重定位。

### 接口设计原则

- 服务层只传递路径、位姿和布尔结果，不绑定具体算法实现。
- 建图、PGO、HBA、ICP 可以通过同一接口层组合，避免循环依赖。
- 结果字段统一为 `success` 和 `message`，便于脚本或 GUI 展示错误原因。

