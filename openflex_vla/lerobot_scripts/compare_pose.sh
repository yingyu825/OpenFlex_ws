#!/bin/bash
# 对比当前位姿与录制时的起点位姿

DATASET_NAME=$1

if [ -z "$DATASET_NAME" ]; then
    echo "用法: ./src/openflex_vla/lerobot_scripts/compare_pose.sh <dataset_name>"
    echo "示例: ./src/openflex_vla/lerobot_scripts/compare_pose.sh my_task"
    exit 1
fi

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
OPENFLEX_VLA_DIR="$(dirname "$SCRIPT_DIR")"
WORKSPACE_DIR="$(cd "$OPENFLEX_VLA_DIR/../.." && pwd)"
POSE_FILE="$WORKSPACE_DIR/start_poses/${DATASET_NAME}_start_pose.txt"

if [ ! -f "$POSE_FILE" ]; then
    echo "错误: 找不到起点位姿文件: $POSE_FILE"
    echo ""
    echo "请先录制数据并记录起点位姿:"
    echo "  ./src/openflex_vla/lerobot_scripts/record_start_pose.sh $DATASET_NAME"
    exit 1
fi

echo "=========================================="
echo "位姿对比"
echo "=========================================="
echo ""
echo "数据集: $DATASET_NAME"
echo ""

# 读取录制时的位姿
echo "录制时的起点位姿:"
echo "----------------------------------------"
RECORDED_ODOM=$(grep -A 50 "Odom Position and Orientation" "$POSE_FILE" | grep -A 50 "position:")

RECORDED_POSITION=$(echo "$RECORDED_ODOM" | grep -A 3 "position:" | tail -3)
REC_X=$(echo "$RECORDED_POSITION" | grep "x:" | awk '{print $2}')
REC_Y=$(echo "$RECORDED_POSITION" | grep "y:" | awk '{print $2}')
REC_Z=$(echo "$RECORDED_POSITION" | grep "z:" | awk '{print $2}')

RECORDED_ORIENTATION=$(echo "$RECORDED_ODOM" | grep -A 4 "orientation:" | tail -4)
REC_QZ=$(echo "$RECORDED_ORIENTATION" | grep "z:" | awk '{print $2}')
REC_QW=$(echo "$RECORDED_ORIENTATION" | grep "w:" | awk '{print $2}')

REC_YAW=$(python3 -c "import math; qz=$REC_QZ; qw=$REC_QW; yaw=math.atan2(2.0*(qw*qz), 1.0-2.0*(qz*qz)); print(f'{yaw:.3f}')")
REC_YAW_DEG=$(python3 -c "import math; print(f'{math.degrees($REC_YAW):.1f}')")

echo "  位置: X=$REC_X, Y=$REC_Y, Z=$REC_Z"
echo "  朝向: Yaw=$REC_YAW rad ($REC_YAW_DEG°)"
echo ""

# 读取当前位姿
if ! ros2 topic list 2>/dev/null | grep -q "/fastlio2/lio_odom"; then
    echo "错误: /fastlio2/lio_odom topic不存在"
    echo "请确保SLAM已启动"
    exit 1
fi

echo "当前odom位姿:"
echo "----------------------------------------"
CURRENT_ODOM=$(ros2 topic echo /fastlio2/lio_odom --once 2>/dev/null)

if [ -z "$CURRENT_ODOM" ]; then
    echo "错误: 无法读取odom数据"
    exit 1
fi

CURRENT_POSITION=$(echo "$CURRENT_ODOM" | grep -A 3 "position:" | tail -3)
CUR_X=$(echo "$CURRENT_POSITION" | grep "x:" | awk '{print $2}')
CUR_Y=$(echo "$CURRENT_POSITION" | grep "y:" | awk '{print $2}')
CUR_Z=$(echo "$CURRENT_POSITION" | grep "z:" | awk '{print $2}')

CURRENT_ORIENTATION=$(echo "$CURRENT_ODOM" | grep -A 4 "orientation:" | tail -4)
CUR_QZ=$(echo "$CURRENT_ORIENTATION" | grep "z:" | awk '{print $2}')
CUR_QW=$(echo "$CURRENT_ORIENTATION" | grep "w:" | awk '{print $2}')

CUR_YAW=$(python3 -c "import math; qz=$CUR_QZ; qw=$CUR_QW; yaw=math.atan2(2.0*(qw*qz), 1.0-2.0*(qz*qz)); print(f'{yaw:.3f}')")
CUR_YAW_DEG=$(python3 -c "import math; print(f'{math.degrees($CUR_YAW):.1f}')")

echo "  位置: X=$CUR_X, Y=$CUR_Y, Z=$CUR_Z"
echo "  朝向: Yaw=$CUR_YAW rad ($CUR_YAW_DEG°)"
echo ""

# 计算差异
echo "位姿差异:"
echo "----------------------------------------"
DIFF=$(python3 << EOF
import math

rec_x, rec_y, rec_yaw = $REC_X, $REC_Y, $REC_YAW
cur_x, cur_y, cur_yaw = $CUR_X, $CUR_Y, $CUR_YAW

dx = cur_x - rec_x
dy = cur_y - rec_y
dyaw = cur_yaw - rec_yaw

# 归一化角度到 [-pi, pi]
while dyaw > math.pi:
    dyaw -= 2 * math.pi
while dyaw < -math.pi:
    dyaw += 2 * math.pi

dist = math.sqrt(dx**2 + dy**2)

print(f"  ΔX: {dx:+.3f} m")
print(f"  ΔY: {dy:+.3f} m")
print(f"  ΔYaw: {dyaw:+.3f} rad ({math.degrees(dyaw):+.1f}°)")
print(f"  距离: {dist:.3f} m")
print()

# 判断是否可以接受
if dist < 0.05 and abs(dyaw) < 0.09:  # 5cm, 5度
    print("✓ 位姿对齐良好！可以开始replay")
    exit(0)
elif dist < 0.2 and abs(dyaw) < 0.35:  # 20cm, 20度
    print("⚠ 位姿有小偏差，但可以接受")
    print("  控制器会自动纠正，可能有轻微抖动")
    exit(0)
else:
    print("✗ 位姿差异较大！")
    print("  建议:")
    print("    1. 将机器人移动到录制时的起点位置")
    print("    2. 或者重启系统，让SLAM重新初始化")
    print("    3. 或者重新录制数据")
    exit(1)
EOF
)

echo "$DIFF"
EXIT_CODE=$?

echo ""
echo "=========================================="

exit $EXIT_CODE
