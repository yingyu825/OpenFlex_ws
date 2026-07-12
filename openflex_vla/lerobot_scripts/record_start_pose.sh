#!/bin/bash
# 记录录制session的起点位姿

DATASET_NAME=$1

if [ -z "$DATASET_NAME" ]; then
    echo "用法: ./src/openflex_vla/lerobot_scripts/record_start_pose.sh <dataset_name>"
    echo "示例: ./src/openflex_vla/lerobot_scripts/record_start_pose.sh my_task"
    exit 1
fi

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
OPENFLEX_VLA_DIR="$(dirname "$SCRIPT_DIR")"
WORKSPACE_DIR="$(cd "$OPENFLEX_VLA_DIR/../.." && pwd)"
POSE_DIR="$WORKSPACE_DIR/start_poses"
POSE_FILE="$POSE_DIR/${DATASET_NAME}_start_pose.txt"

mkdir -p "$POSE_DIR"

echo "=========================================="
echo "记录起点位姿"
echo "=========================================="
echo ""
echo "数据集: $DATASET_NAME"
echo "保存到: $POSE_FILE"
echo ""

if ! ros2 topic list 2>/dev/null | grep -q "/fastlio2/lio_odom"; then
    echo "错误: /fastlio2/lio_odom topic不存在"
    echo "请确保SLAM已启动"
    exit 1
fi

echo "正在读取odom..."
ODOM=$(ros2 topic echo /fastlio2/lio_odom --once 2>/dev/null)

if [ -z "$ODOM" ]; then
    echo "错误: 无法读取odom数据"
    exit 1
fi

# 保存到文件
cat > "$POSE_FILE" << EOF
Dataset: $DATASET_NAME
Date: $(date)
Recorded by: $(whoami)

========================================
Odom Position and Orientation
========================================

$ODOM

========================================
EOF

# 提取并显示关键信息
POSITION=$(echo "$ODOM" | grep -A 3 "position:" | tail -3)
X=$(echo "$POSITION" | grep "x:" | awk '{print $2}')
Y=$(echo "$POSITION" | grep "y:" | awk '{print $2}')
Z=$(echo "$POSITION" | grep "z:" | awk '{print $2}')

ORIENTATION=$(echo "$ODOM" | grep -A 4 "orientation:" | tail -4)
QZ=$(echo "$ORIENTATION" | grep "z:" | awk '{print $2}')
QW=$(echo "$ORIENTATION" | grep "w:" | awk '{print $2}')

YAW=$(python3 -c "import math; qz=$QZ; qw=$QW; yaw=math.atan2(2.0*(qw*qz), 1.0-2.0*(qz*qz)); print(f'{yaw:.3f}')")
YAW_DEG=$(python3 -c "import math; print(f'{math.degrees($YAW):.1f}')")

echo "✓ 起点位姿已记录"
echo ""
echo "位置: X=$X, Y=$Y, Z=$Z"
echo "朝向: Yaw=$YAW rad ($YAW_DEG°)"
echo ""
echo "=========================================="
echo "下一步:"
echo "  1. 开始录制数据"
echo "  2. 每个episode开始前，将机器人移回此位置"
echo "  3. Replay前，使用 ./src/openflex_vla/lerobot_scripts/compare_pose.sh $DATASET_NAME 对比位姿"
echo "=========================================="
