# 升降滑台模组

基于 ROS 2 的 CANopen 直线升降滑台控制系统。包含 ros2_control 硬件接口、自定义控制器、RViz GUI 控制面板和 URDF 描述文件。

---

## 功能包概览

| 功能包 | 说明 |
|--------|------|
| `lift_slide_bringup` | 启动文件和配置，用于启动完整系统 |
| `lift_slide_description` | URDF/Xacro 模型、网格文件和可视化启动 |
| `lift_slide_driver` | ros2_control 硬件接口和自定义控制器 |
| `lift_slide_msgs` | 自定义 ROS 2 消息和服务定义 |
| `lift_slide_panel` | RViz2 Qt 控制面板插件 |

---

## 1. lift_slide_bringup

顶层启动包，启动完整的升降滑台系统，包括 robot_state_publisher、controller_manager、所有控制器，以及可选的 RViz。

### 启动

```bash
# 仿真模式（默认）
ros2 launch lift_slide_bringup lift_slide_bringup.launch.py

# 真实硬件
ros2 launch lift_slide_bringup lift_slide_bringup.launch.py use_fake_hardware:=false can_interface:=can3 node_id:=16
```

### 主要启动参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `use_fake_hardware` | `true` | 是否启用仿真模式 |
| `can_interface` | `can3` | SocketCAN 接口名称 |
| `node_id` | `16` | CANopen 节点 ID |
| `min_height` | `-0.650` | 最小行程位置（米） |
| `max_height` | `0.300` | 最大行程位置（米） |
| `max_velocity_mps` | `0.10` | 最大速度（米/秒） |
| `start_rviz` | `true` | 是否启动 RViz |
| `homing_method` | `27` | CANopen 回零方法（CiA402 6098h） |
| `invert_command` | `true` | 是否反向控制指令 |
| `invert_feedback` | `true` | 是否反向反馈方向 |

### 启动的控制器

- `joint_state_broadcaster` - 标准关节状态广播器
- `lift_velocity_controller` - 速度指令转发控制器（启动时为非活跃状态）
- `lift_position_controller` - 位置指令转发控制器（启动时为非活跃状态）
- `lift_manual_position_controller` - 手动步进/点动位置控制器（活跃状态）
- `lift_state_controller` - 硬件状态到 ROS 话题/服务的桥接控制器

### 配置文件

默认参数位于 `config/ros2_controllers.yaml`。启动文件从该文件读取默认值，并允许通过启动参数覆盖。

---

## 2. lift_slide_description

升降滑台机构的 URDF/Xacro 描述包。

### 内容

- `urdf/lift_slide_module.urdf.xacro` - 主机器人模型
- `urdf/lift_slide_ros2_control.urdf.xacro` - ros2_control 硬件配置宏
- `meshes/` - STL 网格文件（lift_link、plate_link、chest_link、left/right_link0_base）
- `rviz/display.rviz` - RViz 可视化配置

### 连杆与关节

| 连杆 | 说明 |
|------|------|
| `lift_base_link` | 固定底座立柱 |
| `lift_carriage_link` | 运动滑台/托板 |
| `chest_link` | 胸腔外壳（固定于滑台） |
| `left_link0_base` | 左臂安装点（固定于滑台） |
| `right_link0_base` | 右臂安装点（固定于滑台） |

| 关节 | 类型 | 轴向 | 限位 |
|------|------|------|------|
| `lift_joint` | 移动副 | Z | -0.650 至 0.300 m |
| `chest_joint` | 固定 | - | - |
| `left_joint0_base` | 固定 | - | - |
| `right_joint0_base` | 固定 | - | - |

### 启动（仅可视化）

```bash
ros2 launch lift_slide_description display.launch.py
```

参数：`use_joint_state_gui`（默认 true）、`start_rviz`（默认 true）、`min_height`、`max_height`。

### 发布的 TF 坐标系

`lift_base_link` -> `lift_carriage_link` -> `chest_link`、`left_link0_base`、`right_link0_base`

---

## 3. lift_slide_driver

升降滑台机构的 ros2_control 硬件接口和自定义控制器插件。

### 硬件接口插件

**插件名：** `lift_slide_driver/LiftSlideHardwareInterface`  
**类型：** `hardware_interface::SystemInterface`

通过 SocketCAN 与 CANopen 伺服驱动器通信。支持：
- CiA402 状态机管理（使能、失能、故障复位、快速停止）
- 速度模式（模式 3）和位置模式（模式 1）
- 回零模式（模式 6），支持可配置的 DI 映射
- 异步反馈轮询线程
- 位置标定保存/加载
- 限位开关监测（上限位/下限位/原点，通过数字输入）

**命令接口：** `velocity`、`position`（lift_joint）  
**状态接口：** `position`、`velocity`（lift_joint）  
**扩展状态接口：** `cia402_state`、`statusword`、`is_enabled`、`is_fault`、`is_target_reached`、`mode_of_operation`、`homing_state`、`homing_detail`、`homing_complete`、`is_homing`、`upper_limit_switch`、`home_switch`、`lower_limit_switch`、`limit_switch_valid`、`digital_inputs_raw`、`physical_position`、`profile_speed_mps`、`profile_accel_mps2`、`profile_decel_mps2`、`drive_enabled`、`quick_stop_active`  
**扩展命令接口：** `enable_cmd`、`quick_stop_cmd`、`reset_fault_cmd`、`full_reset_cmd`、`homing_cmd`、`set_mode_cmd`、`profile_speed_cmd`、`accel_time_cmd`、`decel_time_cmd`、`hold_position_cmd`

### 控制器插件

| 插件名 | 说明 |
|--------|------|
| `lift_slide_driver/ParamForwardingVelocityController` | 订阅速度指令并转发至硬件接口 |
| `lift_slide_driver/ParamForwardingPositionController` | 订阅位置指令并转发至硬件接口 |
| `lift_slide_driver/LiftSlideStateController` | 将硬件状态桥接到 ROS 话题/服务 |
| `lift_slide_driver/LiftSlideManualPositionController` | 处理步进移动和连续点动，带加速度规划 |

### 发布的话题（LiftSlideStateController）

| 话题 | 类型 | 说明 |
|------|------|------|
| `/lift_slide_driver/motor_status` | `lift_slide_msgs/MotorStatus` | 综合电机状态（约 20 Hz） |
| `/lift_slide_driver/homing_state` | `std_msgs/String` | 回零状态变化 |
| `/lift_slide_driver/limit_switch_state` | `std_msgs/String` | 限位开关状态变化 |

### 订阅的话题（LiftSlideStateController）

| 话题 | 类型 | 说明 |
|------|------|------|
| `~/profile_speed_cmd` | `std_msgs/Float64` | 运行速度设置 |
| `/lift_state_controller/profile_speed_cmd` | `std_msgs/Float64` | 运行速度（面板兼容） |

### 订阅的话题（LiftSlideManualPositionController）

| 话题 | 类型 | 说明 |
|------|------|------|
| `~/step_command` | `std_msgs/Float64MultiArray` | 步进指令 [方向, 步长m, 速度m/s] |
| `~/jog_command` | `std_msgs/Float64` | 点动指令（速度m/s，0停止，符号表示方向） |

### 服务（LiftSlideStateController）

| 服务 | 类型 | 说明 |
|------|------|------|
| `/lift_slide_driver/start_homing` | `std_srvs/Trigger` | 启动回零序列 |
| `/lift_slide_driver/return_home` | `std_srvs/Trigger` | 返回原点位置 |
| `/lift_slide_driver/enable` | `std_srvs/Trigger` | 使能驱动器 |
| `/lift_slide_driver/quick_stop` | `std_srvs/Trigger` | 紧急快速停止 |
| `/lift_slide_driver/hold_position` | `std_srvs/Trigger` | 保持当前位置 |

### 前置条件

- Linux 系统，支持 SocketCAN
- CAN 接口已配置并启动（例如 `sudo ip link set can3 up type can bitrate 500000`）

---

## 4. lift_slide_msgs

自定义 ROS 2 接口定义。

### 消息

**`MotorStatus.msg`** - 综合电机状态消息，包含：
- 运动反馈：position_m、velocity_mps、physical_position_m
- CiA402 驱动状态：statusword、cia402_state、mode_of_operation、is_enabled、is_fault、is_target_reached、is_homing
- 数字输入：digital_inputs_raw、upper_limit_switch、home_switch、lower_limit_switch、limit_switch_valid
- 回零状态：homing_complete、homing_state
- 运行参数：profile_speed_mps、profile_accel_mps2、profile_decel_mps2

### 服务

**`ManualStep.srv`**
- 请求：`direction`（int8：1=上，-1=下）、`step_m`（float64）、`speed_mps`（float64）
- 响应：`success`（bool）、`message`（string）

**`ManualJogStart.srv`**
- 请求：`direction`（int8：1=上，-1=下）、`speed_mps`（float64）
- 响应：`success`（bool）、`message`（string）

---

## 5. lift_slide_panel

用于手动控制升降滑台的 RViz2 面板插件（Qt5）。

**插件名：** `lift_slide_panel/LiftPanel`  
**基类：** `rviz_common::Panel`

### 功能

- 实时位置显示，带图形化进度条（以零点为中心，正方向蓝色，负方向橙色）
- 驱动器使能/失能控制
- 回零：设定零点和返回原点
- 手动移动：上/下按钮支持短按（步进）和长按（点动）
- 速度滑块调节运行速度
- 步长滑块调节位置步进量
- 限位开关状态指示灯（上限位/下限位/原点）
- 急停按钮
- 通信和驱动状态指示

### 订阅的话题

| 话题 | 类型 |
|------|------|
| `/lift_slide_driver/motor_status` | `lift_slide_msgs/MotorStatus` |
| `/lift_slide_driver/homing_state` | `std_msgs/String` |
| `/lift_slide_driver/limit_switch_state` | `std_msgs/String` |

### 发布的话题

| 话题 | 类型 |
|------|------|
| `/lift_position_controller/commands` | `std_msgs/Float64MultiArray` |
| `/lift_state_controller/profile_speed_cmd` | `std_msgs/Float64` |
| `/lift_manual_position_controller/step_command` | `std_msgs/Float64MultiArray` |
| `/lift_manual_position_controller/jog_command` | `std_msgs/Float64` |

### 调用的服务

| 服务 | 类型 |
|------|------|
| `/lift_slide_driver/start_homing` | `std_srvs/Trigger` |
| `/lift_slide_driver/return_home` | `std_srvs/Trigger` |
| `/lift_slide_driver/enable` | `std_srvs/Trigger` |
| `/lift_slide_driver/quick_stop` | `std_srvs/Trigger` |

### 使用方法

使用 bringup 启动文件时，面板会自动加载到 RViz 中。也可以在 RViz 中手动添加：Panels -> Add New Panel -> lift_slide_panel/LiftPanel。

---

## 编译

```bash
cd /path/to/openflex_ws
colcon build --packages-select lift_slide_msgs lift_slide_description lift_slide_driver lift_slide_panel lift_slide_bringup
source install/setup.bash
```

## 前置依赖

- ROS 2（已在 Humble/Iron 上测试）
- ros2_control 和 ros2_controllers
- Qt5（面板插件所需）
- SocketCAN（真实硬件所需）
- xacro

## 许可证

Apache-2.0
