#!/bin/bash
# Configure and verify the wired network used by Livox MID-360.

set -euo pipefail

IFACE="${MID360_IFACE:-eno1}"
HOST_CIDR="${MID360_HOST_CIDR:-192.168.1.50/24}"
LIDAR_IP="${MID360_LIDAR_IP:-192.168.1.173}"
PING_COUNT="${MID360_PING_COUNT:-3}"
CHECK_ONLY=0

usage() {
    cat <<EOF
用法: $0 [--check-only] [--iface IFACE] [--host-cidr CIDR] [--lidar-ip IP]

默认值:
  IFACE      $IFACE
  HOST_CIDR  $HOST_CIDR
  LIDAR_IP   $LIDAR_IP

环境变量也可覆盖默认值:
  MID360_IFACE=eno1
  MID360_HOST_CIDR=192.168.1.50/24
  MID360_LIDAR_IP=192.168.1.173

说明:
  默认模式会将网卡拉起，并在缺少 $HOST_CIDR 时追加该地址。
  脚本默认不 flush 网卡地址，避免误删其它网络配置。
EOF
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --check-only)
            CHECK_ONLY=1
            shift
            ;;
        --iface)
            IFACE="${2:?--iface requires a value}"
            shift 2
            ;;
        --host-cidr)
            HOST_CIDR="${2:?--host-cidr requires a value}"
            shift 2
            ;;
        --lidar-ip)
            LIDAR_IP="${2:?--lidar-ip requires a value}"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "错误: 未知参数 $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

HOST_IP="${HOST_CIDR%%/*}"

echo "=========================================="
echo "MID360 网络配置检查"
echo "=========================================="
echo "网卡:        $IFACE"
echo "主机地址:    $HOST_CIDR"
echo "MID360 地址: $LIDAR_IP"
echo ""

if ! ip link show dev "$IFACE" >/dev/null 2>&1; then
    echo "错误: 找不到网卡 $IFACE"
    echo "可用网卡:"
    ip -brief link show
    exit 1
fi

if [ "$CHECK_ONLY" -eq 0 ]; then
    echo "拉起网卡 $IFACE..."
    sudo ip link set "$IFACE" up
fi

if ip -4 addr show dev "$IFACE" | grep -Fq "$HOST_CIDR"; then
    echo "✓ $IFACE 已配置 $HOST_CIDR"
else
    if [ "$CHECK_ONLY" -eq 1 ]; then
        echo "错误: $IFACE 未配置 $HOST_CIDR"
        echo "修复命令:"
        echo "  $0 --iface $IFACE --host-cidr $HOST_CIDR --lidar-ip $LIDAR_IP"
        exit 1
    fi

    echo "添加地址 $HOST_CIDR 到 $IFACE..."
    sudo ip addr add "$HOST_CIDR" dev "$IFACE"
fi

echo ""
echo "当前 $IFACE IPv4:"
ip -brief -4 addr show dev "$IFACE" || true
echo ""

echo "检查 MID360 连通性..."
if ping -c "$PING_COUNT" -W 1 "$LIDAR_IP"; then
    echo ""
    echo "✓ MID360 网络连通正常"
    echo ""
    echo "启动 ROS 后建议继续验证:"
    echo "  ros2 topic hz /livox/lidar"
    echo "  ros2 topic hz /livox/imu"
    echo "  ros2 topic hz /fastlio2/lio_odom"
else
    echo ""
    echo "错误: 无法 ping 通 $LIDAR_IP"
    echo "请检查:"
    echo "  1. MID360 电源和网线"
    echo "  2. $IFACE 是否为连接 MID360 的网卡"
    echo "  3. MID360_config.json 中的雷达 IP 是否仍为 $LIDAR_IP"
    echo "  4. 主机地址是否为 $HOST_IP/24"
    exit 1
fi
