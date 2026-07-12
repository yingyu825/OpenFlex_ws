# openflex_gui

基于 PyQt5 的 OpenFlex 全身 VR 控制系统管理界面。

## 概述

桌面控制面板，用于管理 CAN 总线接口、检查电机状态、启动/停止集成机器人 bringup 和 VR 遥操作启动文件。设计目的是让操作员无需输入终端命令即可启动整个机器人系统。

## 功能

- **CAN 总线管理**：启用/禁用全部 6 个 CAN 接口（can0-can5），覆盖手臂、头部、升降台和底盘
- **电机状态检查**：查询所有电机子系统（升降台 CANopen、底盘 RS06 转向、底盘 UM 轮毂电机、双臂、头部）
- **整机控制**：启动完整的机器人控制栈（`integrated_robot_bringup.launch.py`）
- **VR 遥操作**：启动/停止 VR 遥操，可选底盘控制模式
- **电量监控**：通过串口接口显示电池电量
- **进程管理**：使用 SIGINT 优雅关闭，超时后强制终止，关闭前失能底盘

## CAN 配置

| 接口 | 波特率 | 功能 |
|------|--------|------|
| `can0` | 1 Mbps | 右臂（Robstride） |
| `can1` | 1 Mbps | 左臂（Robstride） |
| `can2` | 1 Mbps | 头部（Robstride） |
| `can3` | 1 Mbps | 升降台（CANopen） |
| `can4` | 1 Mbps | 底盘驱动（UM 轮毂电机） |
| `can5` | 1 Mbps | 底盘转向（RS06） |

## 使用方法

```bash
# 编译
cd ~/openflex_all/openflex_ws
colcon build --packages-select openflex_gui

# 运行
ros2 run openflex_gui openflex_gui
```

## 前置条件

- Python 3、PyQt5
- ROS 2 工作空间已 source
- CAN 辅助脚本（`enable_can_helper.sh`、`disable_can_helper.sh`）
- `openarmx_arm_driver` 包（用于电机状态查询）
- `openarmx_integrated_bringup` 包（用于机器人启动）
- `openarmx_lerobot` 包（用于 VR 遥操启动）

## 许可证

CC-BY-NC-SA-4.0
