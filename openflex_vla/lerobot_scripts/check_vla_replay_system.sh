#!/bin/bash
# VLA Replay 系统检查脚本
# 使用方法: ./src/openflex_vla/lerobot_scripts/check_vla_replay_system.sh

set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
OPENFLEX_VLA_DIR="$(dirname "$SCRIPT_DIR")"
WORKSPACE_DIR="$(cd "$OPENFLEX_VLA_DIR/../.." && pwd)"

echo "=========================================="
echo "VLA Replay 系统检查"
echo "=========================================="
echo ""

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

PASS=0
FAIL=0
WARN=0

check_pass() {
    echo -e "${GREEN}✓${NC} $1"
    ((PASS++))
}

check_fail() {
    echo -e "${RED}✗${NC} $1"
    ((FAIL++))
}

check_warn() {
    echo -e "${YELLOW}⚠${NC} $1"
    ((WARN++))
}

# 1. 检查ROS环境
echo "1. 检查ROS环境..."
if [ -z "$ROS_DISTRO" ]; then
    check_fail "ROS环境未设置"
    echo "   请运行: source $WORKSPACE_DIR/install/setup.bash"
else
    check_pass "ROS环境已设置 ($ROS_DISTRO)"
fi
echo ""

# 2. 检查launch文件
echo "2. 检查launch文件..."
LAUNCH_FILE="$WORKSPACE_DIR/install/swerve_navigation/share/swerve_navigation/launch/vla_replay.launch.py"
if [ -f "$LAUNCH_FILE" ]; then
    check_pass "vla_replay.launch.py 存在"
else
    check_fail "vla_replay.launch.py 未找到"
    echo "   请运行: colcon build --packages-select swerve_navigation --symlink-install"
fi
echo ""

# 3. 检查ROS节点
echo "3. 检查ROS节点..."
if command -v ros2 &> /dev/null; then
    # 检查robot_state_publisher
    if ros2 node list 2>/dev/null | grep -q "robot_state_publisher"; then
        check_pass "robot_state_publisher 正在运行"
    else
        check_warn "robot_state_publisher 未运行"
        echo "   这是正常的，如果你还没启动 wholebody_vla_record.launch.py"
    fi

    # 检查FAST-LIO2
    if ros2 node list 2>/dev/null | grep -q "fastlio2"; then
        check_pass "FAST-LIO2 正在运行"
    else
        check_warn "FAST-LIO2 未运行"
        echo "   这是正常的，如果你还没启动 wholebody_vla_record.launch.py"
    fi

    # 检查controller_server
    if ros2 node list 2>/dev/null | grep -q "controller_server"; then
        check_pass "controller_server 正在运行"
    else
        check_warn "controller_server 未运行"
        echo "   这是正常的，如果你还没启动 vla_replay.launch.py"
    fi

    # 检查VLA bridge
    if ros2 node list 2>/dev/null | grep -q "vla_path_to_nav2_follow_path"; then
        check_pass "VLA path bridge 正在运行"
    else
        check_warn "VLA path bridge 未运行"
        echo "   这是正常的，如果你还没启动 vla_replay.launch.py"
    fi
else
    check_fail "ros2 命令未找到"
fi
echo ""

# 4. 检查topics
echo "4. 检查ROS topics..."
if command -v ros2 &> /dev/null; then
    # 检查里程计
    if ros2 topic list 2>/dev/null | grep -q "/fastlio2/lio_odom"; then
        check_pass "/fastlio2/lio_odom topic 存在"
        # 检查频率
        ODOM_HZ=$(timeout 3 ros2 topic hz /fastlio2/lio_odom 2>/dev/null | grep "average rate" | awk '{print $3}' || echo "0")
        if (( $(echo "$ODOM_HZ > 5" | bc -l) )); then
            check_pass "里程计频率正常 (${ODOM_HZ} Hz)"
        else
            check_warn "里程计频率较低或无数据"
        fi
    else
        check_warn "/fastlio2/lio_odom topic 不存在"
        echo "   请启动 wholebody_vla_record.launch.py"
    fi

    # 检查joint_states
    if ros2 topic list 2>/dev/null | grep -q "/joint_states"; then
        check_pass "/joint_states topic 存在"
    else
        check_warn "/joint_states topic 不存在"
        echo "   请启动 wholebody_vla_record.launch.py"
    fi

    # 检查VLA路径topic
    if ros2 topic list 2>/dev/null | grep -q "/vla/base_path"; then
        check_pass "/vla/base_path topic 存在"
    else
        check_warn "/vla/base_path topic 不存在"
        echo "   这是正常的，只有在运行 lerobot-replay 时才会出现"
    fi

    # 检查cmd_vel
    if ros2 topic list 2>/dev/null | grep -q "/cmd_vel"; then
        check_pass "/cmd_vel topic 存在"
    else
        check_warn "/cmd_vel topic 不存在"
    fi
else
    check_fail "ros2 命令未找到"
fi
echo ""

# 5. 检查actions
echo "5. 检查ROS actions..."
if command -v ros2 &> /dev/null; then
    if ros2 action list 2>/dev/null | grep -q "/follow_path"; then
        check_pass "/follow_path action 可用"
    else
        check_warn "/follow_path action 不可用"
        echo "   请启动 vla_replay.launch.py"
    fi
else
    check_fail "ros2 命令未找到"
fi
echo ""

# 6. 检查TF树
echo "6. 检查TF树..."
if command -v ros2 &> /dev/null; then
    # 检查odom -> base_link
    if timeout 2 ros2 run tf2_ros tf2_echo odom base_link 2>/dev/null | grep -q "Translation"; then
        check_pass "TF: odom -> base_link 存在"
    else
        check_warn "TF: odom -> base_link 不存在或超时"
        echo "   请确保 FAST-LIO2 正在运行"
    fi
else
    check_fail "ros2 命令未找到"
fi
echo ""

# 7. 检查数据集
echo "7. 检查数据集..."
DATASET_PATH="$HOME/.cache/huggingface/lerobot/local/openflex_base_vla_test"
if [ -d "$DATASET_PATH" ]; then
    check_pass "数据集目录存在: $DATASET_PATH"

    # 检查episode数量
    if [ -d "$DATASET_PATH/videos" ]; then
        EPISODE_COUNT=$(ls -1 "$DATASET_PATH/videos" 2>/dev/null | grep -c "episode_" || echo "0")
        if [ "$EPISODE_COUNT" -gt 0 ]; then
            check_pass "找到 $EPISODE_COUNT 个episodes"
        else
            check_warn "未找到episode数据"
        fi
    fi

    # 检查关键文件
    if [ -f "$DATASET_PATH/meta/info.json" ]; then
        check_pass "数据集元数据存在"
    else
        check_warn "数据集元数据缺失"
    fi
else
    check_warn "数据集目录不存在: $DATASET_PATH"
    echo "   如果你使用了不同的数据集路径，这是正常的"
fi
echo ""

# 8. 检查Python环境
echo "8. 检查Python环境..."
if command -v python3 &> /dev/null; then
    check_pass "Python3 可用"

    # 检查lerobot
    if python3 -c "import lerobot" 2>/dev/null; then
        check_pass "lerobot Python包已安装"
    else
        check_warn "lerobot Python包未安装"
        echo "   如果你使用虚拟环境，请确保已激活"
    fi
else
    check_fail "Python3 未找到"
fi
echo ""

# 总结
echo "=========================================="
echo "检查总结"
echo "=========================================="
echo -e "${GREEN}通过: $PASS${NC}"
echo -e "${YELLOW}警告: $WARN${NC}"
echo -e "${RED}失败: $FAIL${NC}"
echo ""

if [ $FAIL -gt 0 ]; then
    echo "❌ 系统配置有问题，请解决上述失败项"
    exit 1
elif [ $WARN -gt 3 ]; then
    echo "⚠️  系统部分组件未运行，这可能是正常的"
    echo ""
    echo "如果你还没启动系统，请按以下顺序启动:"
    echo ""
    echo "终端1 - 启动机器人硬件和SLAM:"
    echo "  cd $WORKSPACE_DIR"
    echo "  source install/setup.bash"
    echo "  ros2 launch openarmx_lerobot wholebody_vla_record.launch.py"
    echo "  # replay / deployment 时保持 wholebody_vr_teleop.launch.py 不运行"
    echo ""
    echo "终端2 - 启动VLA replay支持:"
    echo "  cd $WORKSPACE_DIR"
    echo "  source install/setup.bash"
    echo "  ./src/openflex_vla/lerobot_scripts/start_vla_replay.sh"
    echo ""
    echo "终端3 - 运行replay:"
    echo "  cd $WORKSPACE_DIR"
    echo "  source install/setup.bash"
    echo "  ./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh --robot.type=openarmx_follower_ros2 --robot.skip_send_action=false ..."
    exit 0
else
    echo "✅ 系统配置正常！"
    echo ""
    echo "下一步:"
    echo "  1. 如果还没启动，运行: ./src/openflex_vla/lerobot_scripts/start_vla_replay.sh"
    echo "  2. 在另一个终端运行 ./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh"
    exit 0
fi
