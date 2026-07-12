# 运控层

本层负责把上层 `/cmd_vel` 底盘速度命令转换成四个舵轮模块的转向角和轮速，并发布底盘里程计。

## 包清单

- `swerve_controller`: ros2_control 控制器插件，包含四转四驱舵轮逆/正运动学、转向角优化、轮速限幅、同步减速和二阶中点法里程计。

## 输入输出

- 输入：`geometry_msgs/Twist`，默认 `/cmd_vel`。
- 输出：转向关节位置命令、驱动轮速度命令。
- 输出：`/odom` 里程计和可选 `odom -> base_link` TF。
- 调试：`/swerve_drive_controller/debug_states`。

## 职责边界

运控层只处理底盘级运动控制，不负责导航路径规划、地图定位、传感器驱动或硬件协议细节。

