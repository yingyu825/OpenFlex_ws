# 硬件与传感器适配层技术说明

## 层级定位

硬件与传感器适配层面向真实设备。它不决定机器人应该怎么运动，只把上层给出的 ros2_control 命令转换成电机协议，并把电机、雷达、IMU 的状态转换成 ROS 2 消息或 ros2_control 状态接口。

## `swerve_hardware`

`swerve_hardware` 实现 ros2_control `SystemInterface`，在 `on_configure` 中打开 CAN 总线、实例化电机驱动、配置 CAN 过滤器，并导出 8 个关节的状态和命令接口。

### RS06 转向电机

RS06 驱动使用扩展 CAN 帧，CAN ID 格式为：

```text
(function_code << 16) | (host_id << 8) | motor_id
```

核心流程：

- 初始化时停止电机。
- 设置 CSP/位置运行模式。
- 写入转向速度限制 `LIMIT_SPD` 和电流限制。
- 根据 `zero_offset` 和当前反馈选择最近的等效零位，避免上电多圈空转。
- 使能电机。
- 写命令时把 ros2_control 的目标角转换为电机侧目标角，并按当前反馈选择最短等效角。
- 读反馈时将原始位置映射到 `[-pi, pi]`，再乘以方向系数。

反馈帧解析：

- bytes 0-1: 位置，映射到约 `[-12.57, 12.57] rad`。
- bytes 2-3: 速度，映射到 `[-50, 50] rad/s`。
- bytes 4-5: 转矩。
- bytes 6-7: 温度。

### UM 轮毂一体机

UM 驱动按 CANopen CiA402 实现，当前使用 Profile Velocity 模式：

- 通过 SDO 写 `6060h` 设置工作模式为 PV。
- 写 `6083h`、`6084h` 设置加减速。
- 通过 `6040h` 执行 shutdown、switch on、enable operation。
- 通过 `60FFh` 写目标速度。
- 配置 TPDO1，周期发布 `6069h` 实际速度和 `6063h` 实际位置。

速度换算：

```text
command(rad/s) -> rpm = command * 60 / (2*pi)
rpm -> 0.1rpm integer -> SDO 60FFh
```

反馈换算：

```text
velocity(rad/s) = velocity_0.1rpm / 10 * 2*pi / 60
position(rad) = encoder_count / position_resolution * 2*pi
```

### 本项目为驱动轮替换作出的修改

当前项目已经把驱动轮替换为 UM 轮毂一体机，因此硬件层不再沿用旧仿真工程中的驱动假设：

- 驱动接口从普通轮速抽象落到 UM CANopen PV 控制。
- `swerve_ros2_control.urdf.xacro` 中驱动轮 `motor_id` 对应 UM node id 1-4。
- 轮速命令增加 UM 最高转速钳制，避免超过厂家额定速度。
- 新增 UM CAN watchdog、TPDO 周期、通信写保护、故障清除、保存类写入间隔等设备级保护。
- 前右、后右驱动方向设置为 `-1`，在硬件层统一消除左右轮安装方向差异。

### CAN 过滤与实时性

`SwerveDriveHardware` 根据实际 RS06 motor id 和 UM node id 设置 CAN 过滤：

- RS06 只接收对应 motor id 的扩展反馈帧。
- UM 接收 TPDO1 `0x180 + node_id` 和 SDO 响应 `0x580 + node_id`。

写命令时转向命令被机械限位钳制，驱动命令被最大轮速钳制。读周期内批量拉取反馈，减少不相关 CAN 帧对控制周期的干扰。

## `livox_ros_driver2`

`livox_ros_driver2` 是传感器适配包，负责连接 Livox 3D LiDAR。对本项目而言，它提供 MID-360 点云与 IMU 原始数据，是 FAST-LIO2、FAST-LIVO、ICP/PGO 等上层算法的输入。

本层不修改 SLAM 算法，只保证传感器时间戳、点云格式和话题输出可被上层消费。

