#!/bin/bash
# VLA Replay 快速启动脚本
# 使用方法: ./src/openflex_vla/lerobot_scripts/start_vla_replay.sh

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
OPENFLEX_VLA_DIR="$(dirname "$SCRIPT_DIR")"
WORKSPACE_DIR="$(cd "$OPENFLEX_VLA_DIR/../.." && pwd)"

echo "=========================================="
echo "VLA Replay 启动脚本"
echo "=========================================="
echo ""
echo "工作空间: $WORKSPACE_DIR"
echo ""

# 检查是否已经source了setup.bash
if [ -z "$ROS_DISTRO" ]; then
    echo "错误: ROS环境未设置"
    echo "请先运行: source $WORKSPACE_DIR/install/setup.bash"
    exit 1
fi

echo "ROS发行版: $ROS_DISTRO"
echo ""

# Show help before running ROS graph checks, so it works even when the robot is
# not running.
for arg in "$@"; do
    if [ "$arg" = "--help" ]; then
        echo "用法: $0 [选项]"
        echo ""
        echo "选项:"
        echo "  --controller-frequency FREQ  控制器频率 (默认: 20.0)"
        echo "  --odom-topic TOPIC          里程计topic (默认: /fastlio2/lio_odom)"
        echo "  --vla-path-topic TOPIC      VLA路径topic (默认: /vla/base_path)"
        echo "  --base-control-mode MODE    pose_tracker 或 follow_path (默认: pose_tracker)"
        echo "  --pose-target-timeout SEC   目标停发后继续追踪最后目标的时间 (默认: 2.0)"
        echo "  --pose-kx K                 pose_tracker X增益 (默认: 0.7)"
        echo "  --pose-ky K                 pose_tracker Y增益 (默认: 0.7)"
        echo "  --pose-k-yaw K              pose_tracker yaw增益 (默认: 0.9)"
        echo "  --pose-max-wz RAD_S         pose_tracker 最大角速度 (默认: 0.25)"
        echo "  --pose-jump-xy M            单次目标XY跳变限幅，单位m (默认: 0.15)"
        echo "  --pose-jump-yaw RAD         单次目标yaw跳变限幅，单位rad (默认: 0.35)"
        echo "  --pose-xy-deadband M        pose_tracker XY死区，单位m (默认: 0.008)"
        echo "  --pose-yaw-deadband RAD     pose_tracker yaw死区，单位rad (默认: 0.015)"
        echo "  --pose-target-alpha A       pose目标滤波alpha，越大越跟随模型 (默认: 0.6)"
        echo "  --help                      显示此帮助信息"
        echo ""
        exit 0
    fi
done

# 检查必要的launch文件是否存在
LAUNCH_FILE="$WORKSPACE_DIR/install/swerve_navigation/share/swerve_navigation/launch/vla_replay.launch.py"
if [ ! -f "$LAUNCH_FILE" ]; then
    echo "错误: vla_replay.launch.py 未找到"
    echo "请先编译: colcon build --packages-select swerve_navigation --symlink-install"
    exit 1
fi

echo "✓ Launch文件已找到"
echo ""

# 检查controller_server是否已经在运行
if ros2 node list 2>/dev/null | grep -q "controller_server"; then
    echo "警告: controller_server 已经在运行"
    echo "如果需要重启，请先停止现有的实例"
    echo ""
    read -p "是否继续? (y/n) " -n 1 -r
    echo
    if [[ ! $REPLY =~ ^[Yy]$ ]]; then
        exit 1
    fi
fi

# 检查SLAM是否在运行
echo "检查系统状态..."
if ! ros2 topic list 2>/dev/null | grep -q "/fastlio2/lio_odom"; then
    echo "警告: /fastlio2/lio_odom topic 未找到"
    echo "请确保已经启动了 wholebody_vla_record.launch.py"
    echo ""
    echo "在另一个终端运行:"
    echo "  cd $WORKSPACE_DIR"
    echo "  source install/setup.bash"
    echo "  ros2 launch openarmx_lerobot wholebody_vla_record.launch.py"
    echo ""
    read -p "SLAM已启动? 按Enter继续..."
fi

echo "✓ 系统检查完成"
echo ""

# 解析命令行参数
CONTROLLER_FREQ="20.0"
ODOM_TOPIC="/fastlio2/lio_odom"
VLA_PATH_TOPIC="/vla/base_path"
BASE_CONTROL_MODE="pose_tracker"
POSE_TARGET_TIMEOUT="2.0"
POSE_KX="0.7"
POSE_KY="0.7"
POSE_K_YAW="0.9"
POSE_MAX_WZ="0.25"
POSE_JUMP_XY="0.15"
POSE_JUMP_YAW="0.35"
POSE_XY_DEADBAND="0.008"
POSE_YAW_DEADBAND="0.015"
POSE_TARGET_ALPHA="0.6"

while [[ $# -gt 0 ]]; do
    case $1 in
        --controller-frequency)
            CONTROLLER_FREQ="$2"
            shift 2
            ;;
        --odom-topic)
            ODOM_TOPIC="$2"
            shift 2
            ;;
        --vla-path-topic)
            VLA_PATH_TOPIC="$2"
            shift 2
            ;;
        --base-control-mode)
            BASE_CONTROL_MODE="$2"
            shift 2
            ;;
        --pose-target-timeout)
            POSE_TARGET_TIMEOUT="$2"
            shift 2
            ;;
        --pose-kx)
            POSE_KX="$2"
            shift 2
            ;;
        --pose-ky)
            POSE_KY="$2"
            shift 2
            ;;
        --pose-k-yaw)
            POSE_K_YAW="$2"
            shift 2
            ;;
        --pose-max-wz)
            POSE_MAX_WZ="$2"
            shift 2
            ;;
        --pose-jump-xy)
            POSE_JUMP_XY="$2"
            shift 2
            ;;
        --pose-jump-yaw)
            POSE_JUMP_YAW="$2"
            shift 2
            ;;
        --pose-xy-deadband)
            POSE_XY_DEADBAND="$2"
            shift 2
            ;;
        --pose-yaw-deadband)
            POSE_YAW_DEADBAND="$2"
            shift 2
            ;;
        --pose-target-alpha)
            POSE_TARGET_ALPHA="$2"
            shift 2
            ;;
        *)
            echo "未知选项: $1"
            echo "使用 --help 查看帮助"
            exit 1
            ;;
    esac
done

echo "启动参数:"
echo "  控制器频率: $CONTROLLER_FREQ Hz"
echo "  里程计topic: $ODOM_TOPIC"
echo "  VLA路径topic: $VLA_PATH_TOPIC"
echo "  底盘控制模式: $BASE_CONTROL_MODE"
echo "  pose目标超时: $POSE_TARGET_TIMEOUT s"
echo "  pose增益: kx=$POSE_KX ky=$POSE_KY k_yaw=$POSE_K_YAW"
echo "  pose最大角速度: $POSE_MAX_WZ rad/s"
echo "  pose目标跳变限幅: xy=$POSE_JUMP_XY m yaw=$POSE_JUMP_YAW rad"
echo "  pose XY死区: $POSE_XY_DEADBAND m"
echo "  pose yaw死区: $POSE_YAW_DEADBAND rad"
echo "  pose目标滤波alpha: $POSE_TARGET_ALPHA"
echo ""

echo "=========================================="
echo "启动 VLA Replay 支持..."
echo "=========================================="
echo ""
echo "这将启动:"
echo "  1. future_odom_pose_tracker (默认: pose目标闭环输出 /cmd_vel_raw)"
echo "  2. cmd_vel replay conditioner + velocity_smoother"
echo "  3. 如使用 --base-control-mode follow_path，则启动旧 Nav2 FollowPath 链路"
echo ""
echo "启动后，在另一个终端运行 lerobot-replay 命令"
echo "按 Ctrl+C 停止"
echo ""

# 启动launch文件
ros2 launch swerve_navigation vla_replay.launch.py \
    controller_frequency:=$CONTROLLER_FREQ \
    odom_topic:=$ODOM_TOPIC \
    vla_path_topic:=$VLA_PATH_TOPIC \
    base_control_mode:=$BASE_CONTROL_MODE \
    pose_tracker_target_timeout:=$POSE_TARGET_TIMEOUT \
    pose_tracker_kx:=$POSE_KX \
    pose_tracker_ky:=$POSE_KY \
    pose_tracker_k_yaw:=$POSE_K_YAW \
    pose_tracker_max_wz:=$POSE_MAX_WZ \
    pose_tracker_jump_limit_xy:=$POSE_JUMP_XY \
    pose_tracker_jump_limit_yaw:=$POSE_JUMP_YAW \
    pose_tracker_xy_deadband:=$POSE_XY_DEADBAND \
    pose_tracker_yaw_deadband:=$POSE_YAW_DEADBAND \
    pose_tracker_target_filter_alpha:=$POSE_TARGET_ALPHA
