# lift_slide_panel

用于手动控制升降滑台的 RViz2 面板插件（Qt5）。

**插件名：** `lift_slide_panel/LiftPanel`
**基类：** `rviz_common::Panel`

## 功能

- 实时位置显示，带图形化进度条（以零点为中心，正方向蓝色，负方向橙色）
- 驱动器使能/失能控制
- 回零：设定零点和返回原点
- 手动移动：上/下按钮支持短按（步进）和长按（点动）
- 速度滑块调节运行速度
- 步长滑块调节位置步进量
- 限位开关状态指示灯（上限位/下限位/原点）
- 急停按钮
- 通信和驱动状态指示

## 订阅的话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/lift_slide_driver/motor_status` | `lift_slide_msgs/MotorStatus` | 综合电机状态 |
| `/lift_slide_driver/homing_state` | `std_msgs/String` | 回零状态变化 |
| `/lift_slide_driver/limit_switch_state` | `std_msgs/String` | 限位开关状态变化 |

## 发布的话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/lift_position_controller/commands` | `std_msgs/Float64MultiArray` | 位置指令 |
| `/lift_state_controller/profile_speed_cmd` | `std_msgs/Float64` | 运行速度设置 |
| `/lift_manual_position_controller/step_command` | `std_msgs/Float64MultiArray` | 步进指令 [方向, 步长m, 速度m/s] |
| `/lift_manual_position_controller/jog_command` | `std_msgs/Float64` | 点动指令 |

## 调用的服务

| 服务 | 类型 | 说明 |
|------|------|------|
| `/lift_slide_driver/start_homing` | `std_srvs/Trigger` | 启动回零序列 |
| `/lift_slide_driver/return_home` | `std_srvs/Trigger` | 返回原点位置 |
| `/lift_slide_driver/enable` | `std_srvs/Trigger` | 使能驱动器 |
| `/lift_slide_driver/quick_stop` | `std_srvs/Trigger` | 紧急快速停止 |

## 使用方法

使用 bringup 启动文件时，面板会自动加载到 RViz 中。也可以在 RViz 中手动添加：Panels -> Add New Panel -> lift_slide_panel/LiftPanel。

## 编译

```bash
colcon build --packages-select lift_slide_panel
source install/setup.bash
```

## 前置依赖

- ROS 2（Humble/Iron）
- rviz_common
- Qt5
- pluginlib
- lift_slide_msgs
- std_msgs、std_srvs

## 许可证

Apache-2.0
