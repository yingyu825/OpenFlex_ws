# openflex_gui

PyQt5-based GUI application for managing the OpenFlex whole-body VR control system.

## Overview

A desktop control panel that manages CAN bus interfaces, checks motor status, and starts/stops the integrated robot bringup and VR teleoperation launch files. Designed for operators to bring the entire robot system online without typing terminal commands.

## Features

- **CAN Bus Management**: Enable/disable all 6 CAN interfaces (can0-can5) for arms, head, lift, and chassis
- **Motor Status Check**: Query all motor subsystems (lift CANopen, chassis RS06 steering, chassis UM hub motors, dual arms, head)
- **Integrated Bringup**: Launch the full robot control stack (`integrated_robot_bringup.launch.py`)
- **VR Teleoperation**: Start/stop VR teleop with optional chassis control mode
- **Battery Monitor**: Display battery level via serial interface
- **Process Management**: Graceful shutdown with SIGINT, forced kill after timeout, chassis deactivation before shutdown

## CAN Configuration

| Interface | Baudrate | Function |
|-----------|----------|----------|
| `can0` | 1 Mbps | Right arm (Robstride) |
| `can1` | 1 Mbps | Left arm (Robstride) |
| `can2` | 1 Mbps | Head (Robstride) |
| `can3` | 1 Mbps | Lift (CANopen) |
| `can4` | 1 Mbps | Chassis driving (UM hub motors) |
| `can5` | 1 Mbps | Chassis steering (RS06) |

## Usage

```bash
# Build
cd ~/openflex_all/openflex_ws
colcon build --packages-select openflex_gui

# Run
ros2 run openflex_gui openflex_gui
```

## Prerequisites

- Python 3, PyQt5
- ROS 2 workspace sourced
- CAN helper scripts (`enable_can_helper.sh`, `disable_can_helper.sh`)
- `openarmx_arm_driver` package (for motor status queries)
- `openarmx_integrated_bringup` package (for robot launch)
- `openarmx_lerobot` package (for VR teleop launch)

## License

CC-BY-NC-SA-4.0
