# 底盘工程总览

`openflex_chassis` 目录是 OpenFlex 底盘相关 ROS 2 包的集中工作区，面向四转四驱舵轮底盘的实车控制、传感器接入、建图定位、导航、系统启动和通用工具维护。整体结构按功能分层组织，各层尽量保持清晰边界：底层负责模型与硬件，上层负责控制、建图、定位和导航，启动层负责把各模块组合成完整系统。

## 目录结构

- `base_model_interface_layer`: 基础模型与接口层。包含舵轮底盘 URDF/Xacro、坐标系、ros2_control 硬件资源描述，以及建图、重定位、地图保存等自定义服务接口。
- `hardware_sensor_layer`: 硬件与传感器适配层。包含舵轮电机 ros2_control 硬件接口、CAN 总线驱动适配，以及 Livox MID-360 雷达驱动。
- `motion_control_layer`: 运控层。包含 `swerve_controller` 控制器插件，将 `/cmd_vel` 转换为四个舵轮模块的转向角和轮速，并发布底盘里程计。
- `mapping_localization_layer`: 建图定位层。包含 FAST-LIO2、FAST-LIVO、PGO、HBA、ICP 重定位等模块，用于点云/视觉/惯性建图、地图优化和 `map -> odom` 校正。
- `navigation_layer`: 导航层。包含 Nav2 参数、行为树、点云转激光、安全门、路径跟踪辅助，以及基于 acados 的 NMPC 控制器插件。
- `system_bringup_layer`: 系统启动集成层。包含实车底盘启动文件、controller_manager 配置、关节记录/绘图、遥控和 VR/腰部联动脚本。
- `simulation_layer`: 仿真对接层。当前主要记录与旧 Gazebo 仿真工程的边界和同步原则，后续仿真包应以当前实车模型和控制参数为准。
- `tools_common_layer`: 工具与通用依赖层。包含 vikit 通用视觉几何库、ROS 桥接工具、Python 辅助工具，以及 PCD 转 Nav2 栅格地图工具。

## 主要数据流

实车运行时，底盘模型和硬件资源由 `base_model_interface_layer` 描述，`system_bringup_layer` 负责解析模型并启动 `ros2_control`。`hardware_sensor_layer` 连接真实电机、CAN 总线和雷达等传感器；`motion_control_layer` 接收上层 `/cmd_vel`，输出关节级控制命令并生成 `/odom`。

建图或导航时，MID-360、D435、IMU 等传感器数据进入 `mapping_localization_layer`，由 LIO/LIVO、PGO、HBA 或 ICP 模块生成地图、定位结果和 `map -> odom` 校正。`navigation_layer` 消费地图、定位和障碍物信息，通过 Nav2 或 NMPC 路径跟踪输出 `/cmd_vel`，再交给运控层执行。

简化链路如下：

```text
传感器/电机硬件
  -> hardware_sensor_layer
  -> motion_control_layer / mapping_localization_layer
  -> navigation_layer
  -> /cmd_vel
  -> motion_control_layer
  -> ros2_control 硬件接口
```

## 常用入口

- 实车底盘启动：`system_bringup_layer/swerve_bringup/launch/swerve_drive.launch.py`
- D435 启动：`system_bringup_layer/swerve_bringup/launch/d435.launch.py`
- LIO 建图/定位：`mapping_localization_layer/fastlio2/launch/lio_launch.py`
- LIVO 建图：`mapping_localization_layer/fast_livo/launch/swerve_lio.launch.py`
- PGO 回环优化：`mapping_localization_layer/pgo/launch/pgo_launch.py`
- ICP 重定位：`mapping_localization_layer/icp_registration/launch/icp.launch.py`
- Nav2 全系统导航：`navigation_layer/swerve_navigation/launch/full_system.launch.py`
- 建图导航辅助：`navigation_layer/swerve_navigation/launch/mapping.launch.py`

## 关键约定

- 主体坐标系以 `base_link` 为核心，平面投影使用 `base_footprint`。
- 四个舵轮模块顺序统一为 `fl`, `fr`, `bl`, `br`。
- 转向关节命名为 `<prefix>_steering_joint`，驱动轮关节命名为 `<prefix>_wheel_joint`。
- 当前底盘几何基准为轴距 0.42 m、轮距 0.52 m、轮半径 0.075 m。
- 运动控制、硬件协议、建图定位、导航规划分别放在对应层中维护，避免跨层复制配置或算法实现。

## 维护建议

修改底盘模型、坐标系或 service 接口时，优先更新 `base_model_interface_layer`，再检查运控、导航和建图参数是否同步。修改电机、CAN 或传感器协议时，应限制在 `hardware_sensor_layer` 内。修改 `/cmd_vel` 到关节命令的控制逻辑时，应集中在 `motion_control_layer`。导航和建图算法调参应优先在各自层内完成，系统级组合逻辑放在 `system_bringup_layer`。

各子目录下已有更详细的 `README.zh-CN.md` 和 `TECHNICAL.md`，需要了解具体包、参数和边界时，应优先阅读对应层文档。
