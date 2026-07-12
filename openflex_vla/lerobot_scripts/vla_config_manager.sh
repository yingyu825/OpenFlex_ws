#!/bin/bash
# VLA Replay 配置切换脚本

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
OPENFLEX_VLA_DIR="$(dirname "$SCRIPT_DIR")"
WORKSPACE_DIR="$(cd "$OPENFLEX_VLA_DIR/../.." && pwd)"
CONFIG_DIR="$WORKSPACE_DIR/src/chassis/navigation_layer/swerve_navigation/config"

echo "=========================================="
echo "VLA Replay 配置管理"
echo "=========================================="
echo ""

# 检查配置文件
ORIGINAL_CONFIG="$CONFIG_DIR/nav2_params.yaml"
VLA_CONFIG="$CONFIG_DIR/nav2_params_vla_replay.yaml"

if [ ! -f "$ORIGINAL_CONFIG" ]; then
    echo "错误: 原始配置文件不存在: $ORIGINAL_CONFIG"
    exit 1
fi

if [ ! -f "$VLA_CONFIG" ]; then
    echo "错误: VLA配置文件不存在: $VLA_CONFIG"
    exit 1
fi

echo "可用配置:"
echo "  1. 原始配置 (nav2_params.yaml) - 用于正常导航"
echo "  2. VLA优化配置 (nav2_params_vla_replay.yaml) - 用于VLA replay，减少抖动"
echo ""

# 显示当前配置
LAUNCH_FILE="$WORKSPACE_DIR/src/chassis/navigation_layer/swerve_navigation/launch/vla_replay.launch.py"
if grep -q "nav2_params_vla_replay.yaml" "$LAUNCH_FILE"; then
    echo "当前使用: VLA优化配置 ✓"
    CURRENT="vla"
else
    echo "当前使用: 原始配置"
    CURRENT="original"
fi
echo ""

# 显示配置差异
echo "配置对比:"
echo "┌─────────────────────────────┬──────────────┬──────────────┐"
echo "│ 参数                        │ 原始配置     │ VLA优化配置  │"
echo "├─────────────────────────────┼──────────────┼──────────────┤"
echo "│ Q_theta (航向权重)          │ 8.0          │ 3.0          │"
echo "│ R_alpha (角加速度惩罚)      │ 0.12         │ 0.25         │"
echo "│ vx_max (最大线速度)         │ 0.50 m/s     │ 0.30 m/s     │"
echo "│ omega_max (最大角速度)      │ 1.0 rad/s    │ 0.6 rad/s    │"
echo "│ path_timeout (路径超时)     │ 0.5 s        │ 1.0 s        │"
echo "│ heading_smoothing (航向平滑)│ 0.15         │ 0.25         │"
echo "└─────────────────────────────┴──────────────┴──────────────┘"
echo ""

# 显示关键参数详情
echo "VLA优化配置的改进:"
echo "  ✓ 降低航向权重 - 减少快速转向和抖动"
echo "  ✓ 增加控制平滑性 - 更平滑的加速度变化"
echo "  ✓ 降低速度限制 - 提高稳定性"
echo "  ✓ 增加路径超时 - 减少频繁取消"
echo "  ✓ 放宽容差 - 减少不必要的调整"
echo ""

# 提供操作选项
if [ "$1" == "--info" ]; then
    exit 0
fi

echo "操作选项:"
echo "  1. 查看VLA配置详情"
echo "  2. 查看原始配置详情"
echo "  3. 比较两个配置文件"
echo "  4. 退出"
echo ""

read -p "请选择 (1-4): " choice

case $choice in
    1)
        echo ""
        echo "=== VLA优化配置详情 ==="
        echo ""
        grep -A 50 "FollowPath:" "$VLA_CONFIG" | head -60
        ;;
    2)
        echo ""
        echo "=== 原始配置详情 ==="
        echo ""
        grep -A 50 "FollowPath:" "$ORIGINAL_CONFIG" | head -60
        ;;
    3)
        echo ""
        echo "=== 配置差异 ==="
        echo ""
        if command -v diff &> /dev/null; then
            diff -u "$ORIGINAL_CONFIG" "$VLA_CONFIG" | grep -A 3 -B 3 "FollowPath" | head -80
        else
            echo "diff命令不可用，无法比较"
        fi
        ;;
    4)
        echo "退出"
        exit 0
        ;;
    *)
        echo "无效选择"
        exit 1
        ;;
esac

echo ""
echo "注意: vla_replay.launch.py 已配置为使用VLA优化配置"
echo "如需修改，请编辑: $LAUNCH_FILE"
