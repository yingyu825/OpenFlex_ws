# lift_slide_msgs

升降滑台电机系统的自定义 ROS 2 消息和服务定义。

## 消息

### MotorStatus.msg

综合电机状态消息，包含：

- **运动反馈：** `position_m`、`velocity_mps`、`physical_position_m`
- **CiA402 驱动状态：** `statusword`、`cia402_state`、`mode_of_operation`、`is_enabled`、`is_fault`、`is_target_reached`、`is_homing`
- **数字输入：** `digital_inputs_raw`、`upper_limit_switch`、`home_switch`、`lower_limit_switch`、`limit_switch_valid`
- **回零状态：** `homing_complete`、`homing_state`
- **运行参数：** `profile_speed_mps`、`profile_accel_mps2`、`profile_decel_mps2`

## 服务

### ManualStep.srv

请求离散步进移动。

- **请求：** `direction`（int8：1=上，-1=下）、`step_m`（float64）、`speed_mps`（float64）
- **响应：** `success`（bool）、`message`（string）

### ManualJogStart.srv

启动连续点动。

- **请求：** `direction`（int8：1=上，-1=下）、`speed_mps`（float64）
- **响应：** `success`（bool）、`message`（string）

## 编译

```bash
colcon build --packages-select lift_slide_msgs
source install/setup.bash
```

注意：此包必须在依赖它的包（lift_slide_driver、lift_slide_panel）之前编译。

## 前置依赖

- ROS 2（Humble/Iron）
- rosidl_default_generators
- builtin_interfaces

## 许可证

Apache-2.0
