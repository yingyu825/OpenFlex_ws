#!/usr/bin/env python3
"""
显示VLA数据集中每个episode的初始位姿
帮助用户在replay前将机器人移动到正确的起始位置
"""

import sys
import json
from pathlib import Path
import numpy as np

def load_episode_info(dataset_path, episode_idx):
    """加载episode的初始位姿信息"""
    dataset_path = Path(dataset_path)

    # 加载info.json
    info_path = dataset_path / "meta" / "info.json"
    if not info_path.exists():
        print(f"错误: 找不到 {info_path}")
        return None

    with open(info_path, 'r') as f:
        info = json.load(f)

    total_episodes = info.get('total_episodes', 0)
    if episode_idx >= total_episodes:
        print(f"错误: episode {episode_idx} 不存在（总共 {total_episodes} 个episodes）")
        return None

    # 加载episode数据
    data_path = dataset_path / "data" / "chunk-000" / "file-000.parquet"
    if not data_path.exists():
        print(f"错误: 找不到数据文件 {data_path}")
        return None

    try:
        import pandas as pd
        df = pd.read_parquet(data_path)

        # 筛选指定episode
        episode_data = df[df['episode_index'] == episode_idx]
        if len(episode_data) == 0:
            print(f"错误: episode {episode_idx} 没有数据")
            return None

        # 获取第一帧的observation（机器人初始位姿）
        first_frame = episode_data.iloc[0]

        # 提取odom信息
        odom_x = first_frame.get('observation.state.odom_x', 0.0)
        odom_y = first_frame.get('observation.state.odom_y', 0.0)
        odom_theta = first_frame.get('observation.state.odom_theta', 0.0)

        # 提取底盘目标位姿，兼容新的 pose schema 和旧的 trajectory schema。
        base_path_x = first_frame.get('action.base_target_x', first_frame.get('action.base_path_00_x', 0.0))
        base_path_y = first_frame.get('action.base_target_y', first_frame.get('action.base_path_00_y', 0.0))
        base_path_theta = first_frame.get(
            'action.base_target_theta',
            first_frame.get('action.base_path_00_theta', 0.0),
        )

        return {
            'episode_idx': episode_idx,
            'total_frames': len(episode_data),
            'initial_odom': {
                'x': float(odom_x),
                'y': float(odom_y),
                'theta': float(odom_theta),
                'theta_deg': float(np.rad2deg(odom_theta))
            },
            'first_target': {
                'x': float(base_path_x),
                'y': float(base_path_y),
                'theta': float(base_path_theta),
                'theta_deg': float(np.rad2deg(base_path_theta))
            }
        }
    except ImportError:
        print("错误: 需要安装 pandas 和 pyarrow")
        print("运行: pip install pandas pyarrow")
        return None
    except Exception as e:
        print(f"错误: 加载数据失败: {e}")
        return None

def main():
    if len(sys.argv) < 2:
        print("用法: python3 show_episode_initial_pose.py <dataset_path> [episode_idx]")
        print("示例: python3 show_episode_initial_pose.py ~/.cache/huggingface/lerobot/local/openflex_base_vla_test 0")
        sys.exit(1)

    dataset_path = sys.argv[1]
    episode_idx = int(sys.argv[2]) if len(sys.argv) > 2 else 0

    print("=" * 80)
    print(f"VLA Episode 初始位姿信息")
    print("=" * 80)
    print(f"数据集: {dataset_path}")
    print(f"Episode: {episode_idx}")
    print()

    info = load_episode_info(dataset_path, episode_idx)
    if info is None:
        sys.exit(1)

    print(f"总帧数: {info['total_frames']}")
    print()

    print("录制开始时的机器人位姿 (observation.state.odom_*):")
    print(f"  X:     {info['initial_odom']['x']:8.3f} m")
    print(f"  Y:     {info['initial_odom']['y']:8.3f} m")
    print(f"  Theta: {info['initial_odom']['theta']:8.3f} rad ({info['initial_odom']['theta_deg']:6.1f}°)")
    print()

    print("第一个目标位姿 (action.base_target_* 或 action.base_path_00_*):")
    print(f"  X:     {info['first_target']['x']:8.3f} m")
    print(f"  Y:     {info['first_target']['y']:8.3f} m")
    print(f"  Theta: {info['first_target']['theta']:8.3f} rad ({info['first_target']['theta_deg']:6.1f}°)")
    print()

    # 计算相对位移
    dx = info['first_target']['x'] - info['initial_odom']['x']
    dy = info['first_target']['y'] - info['initial_odom']['y']
    dtheta = info['first_target']['theta'] - info['initial_odom']['theta']

    # 归一化角度到 [-pi, pi]
    while dtheta > np.pi:
        dtheta -= 2 * np.pi
    while dtheta < -np.pi:
        dtheta += 2 * np.pi

    print("第一步运动 (相对位移):")
    print(f"  ΔX:     {dx:8.3f} m")
    print(f"  ΔY:     {dy:8.3f} m")
    print(f"  ΔTheta: {dtheta:8.3f} rad ({np.rad2deg(dtheta):6.1f}°)")
    print()

    print("=" * 80)
    print("Replay 建议:")
    print("=" * 80)
    print()
    print("方案1: 手动对齐初始位姿（推荐）")
    print("  在replay前，将机器人移动到以下位置:")
    print(f"    X = {info['initial_odom']['x']:.3f} m")
    print(f"    Y = {info['initial_odom']['y']:.3f} m")
    print(f"    朝向 = {info['initial_odom']['theta_deg']:.1f}°")
    print()
    print("  如何对齐:")
    print("    1. 在RViz中查看当前odom位姿")
    print("    2. 手动移动机器人到上述位置")
    print("    3. 或者在SLAM初始化时将机器人放在相同位置")
    print()

    print("方案2: 使用相对轨迹（需要修改代码）")
    print("  修改lerobot-replay，将绝对轨迹转换为相对轨迹")
    print("  这需要在replay时减去初始odom位姿")
    print()

    print("方案3: 重新录制数据")
    print("  在录制前，确保机器人位于 odom 原点 (0, 0, 0)")
    print("  这样replay时也从原点开始即可")
    print()

    print("=" * 80)
    print("当前odom位姿检查:")
    print("=" * 80)
    print()
    print("在另一个终端运行以下命令查看当前位姿:")
    print("  ros2 topic echo /fastlio2/lio_odom --once")
    print()
    print("对比当前位姿与录制初始位姿，如果差异很大，就会导致抖动")
    print()

if __name__ == '__main__':
    main()
