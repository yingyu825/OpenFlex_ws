#!/bin/bash
# 检查当前odom位姿

echo "=========================================="
echo "当前Odom位姿"
echo "=========================================="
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

# 提取位置
POSITION=$(echo "$ODOM" | grep -A 3 "position:" | tail -3)
X=$(echo "$POSITION" | grep "x:" | awk '{print $2}')
Y=$(echo "$POSITION" | grep "y:" | awk '{print $2}')
Z=$(echo "$POSITION" | grep "z:" | awk '{print $2}')

# 提取朝向（四元数）
ORIENTATION=$(echo "$ODOM" | grep -A 4 "orientation:" | tail -4)
QX=$(echo "$ORIENTATION" | grep "x:" | awk '{print $2}')
QY=$(echo "$ORIENTATION" | grep "y:" | awk '{print $2}')
QZ=$(echo "$ORIENTATION" | grep "z:" | awk '{print $2}')
QW=$(echo "$ORIENTATION" | grep "w:" | awk '{print $2}')

# 计算yaw角（简化公式）
YAW=$(python3 -c "import math; qz=$QZ; qw=$QW; yaw=math.atan2(2.0*(qw*qz), 1.0-2.0*(qz*qz)); print(f'{yaw:.3f}')")
YAW_DEG=$(python3 -c "import math; print(f'{math.degrees($YAW):.1f}')")

echo "位置 (Position):"
echo "  X: $X m"
echo "  Y: $Y m"
echo "  Z: $Z m"
echo ""
echo "朝向 (Orientation):"
echo "  Yaw: $YAW rad ($YAW_DEG°)"
echo "  四元数: x=$QX, y=$QY, z=$QZ, w=$QW"
echo ""
echo "=========================================="
