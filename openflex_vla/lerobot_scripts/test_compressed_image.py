#!/usr/bin/env python3
# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
# https://www.openarmx.com

"""
测试压缩图像话题订阅和解码。

用于验证 ROS2 CompressedImage 话题是否正常工作。
"""

import sys
import time
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
import cv2
import numpy as np


def format_summary_lines(topic: str, duration_s: float, total_frames: int) -> list[str]:
    """Build final diagnostic summary lines."""
    avg_fps = total_frames / duration_s if duration_s > 0 else 0.0
    lines = [
        f'总接收帧数: {total_frames}',
        f'平均 FPS: {avg_fps:.1f}',
    ]
    if total_frames == 0:
        lines.extend(
            [
                f'警告: 未收到图像。脚本已启动，但话题 {topic} 在测试期间没有可用帧。',
                '建议: 先运行 ros2 topic hz <topic> 确认压缩话题是否真正发布消息。',
            ]
        )
    return lines


class CompressedImageTester(Node):
    def __init__(self, topic: str):
        super().__init__('compressed_image_tester')

        self.topic = topic
        self.frame_count = 0
        self.total_frames = 0
        self.last_time = time.time()
        self.fps = 0.0
        self.latest_frame = None

        # 配置 QoS
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # 创建订阅者
        self.subscription = self.create_subscription(
            CompressedImage,
            topic,
            self.image_callback,
            qos_profile,
        )

        self.get_logger().info(f'订阅压缩图像话题: {topic}')
        self.get_logger().info('等待接收图像...')

    def image_callback(self, msg: CompressedImage):
        """处理接收到的压缩图像"""
        try:
            # 解码 JPEG 压缩图像
            np_arr = np.frombuffer(msg.data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            if frame is None:
                self.get_logger().error('解码失败！')
                return

            self.latest_frame = frame
            self.frame_count += 1
            self.total_frames += 1

            # 计算 FPS
            now = time.time()
            if now - self.last_time >= 1.0:
                self.fps = self.frame_count / (now - self.last_time)
                self.get_logger().info(
                    f'接收: {self.frame_count} 帧 | '
                    f'FPS: {self.fps:.1f} | '
                    f'分辨率: {frame.shape[1]}×{frame.shape[0]} | '
                    f'压缩大小: {len(msg.data) / 1024:.1f} KB'
                )
                self.frame_count = 0
                self.last_time = now

        except Exception as e:
            self.get_logger().error(f'处理图像时出错: {e}')

    def show_latest_frame(self):
        """显示最新接收的图像"""
        if self.latest_frame is not None:
            cv2.imshow(f'Compressed Image: {self.topic}', self.latest_frame)
            cv2.waitKey(1)


def main():
    parser = argparse.ArgumentParser(description='测试 ROS2 压缩图像话题')
    parser.add_argument(
        '--topic',
        type=str,
        default='/cam_right/color/image/compressed',
        help='要订阅的压缩图像话题'
    )
    parser.add_argument(
        '--display',
        action='store_true',
        help='显示图像窗口'
    )
    parser.add_argument(
        '--duration',
        type=int,
        default=10,
        help='测试持续时间（秒）'
    )

    args = parser.parse_args()

    rclpy.init()

    tester = CompressedImageTester(args.topic)

    print(f'\n{"="*60}')
    print(f'压缩图像话题测试')
    print(f'{"="*60}')
    print(f'话题: {args.topic}')
    print(f'持续时间: {args.duration} 秒')
    print(f'显示图像: {"是" if args.display else "否"}')
    print(f'{"="*60}\n')

    start_time = time.time()

    try:
        while rclpy.ok() and (time.time() - start_time) < args.duration:
            rclpy.spin_once(tester, timeout_sec=0.1)

            if args.display:
                tester.show_latest_frame()

    except KeyboardInterrupt:
        print('\n用户中断')

    finally:
        if args.display:
            cv2.destroyAllWindows()

        elapsed_s = time.time() - start_time
        total_frames = tester.total_frames
        tester.destroy_node()
        rclpy.shutdown()

        print(f'\n{"="*60}')
        print(f'测试完成')
        for line in format_summary_lines(args.topic, elapsed_s, total_frames):
            print(line)
        print(f'{"="*60}\n')


if __name__ == '__main__':
    main()
