#!/usr/bin/env python3
# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
# https://www.openarmx.com

"""Republish raw ROS images as JPEG CompressedImage with sensor-stream QoS."""

from __future__ import annotations

import argparse

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CompressedImage, Image


def make_sensor_stream_qos(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


def _parse_reliability(value: str) -> ReliabilityPolicy:
    normalized = value.strip().lower()
    if normalized == "reliable":
        return ReliabilityPolicy.RELIABLE
    if normalized == "best_effort":
        return ReliabilityPolicy.BEST_EFFORT
    raise ValueError(f"unsupported reliability policy: {value!r}")


def _parse_durability(value: str) -> DurabilityPolicy:
    normalized = value.strip().lower()
    if normalized == "transient_local":
        return DurabilityPolicy.TRANSIENT_LOCAL
    if normalized == "volatile":
        return DurabilityPolicy.VOLATILE
    raise ValueError(f"unsupported durability policy: {value!r}")


def make_input_qos(
    *,
    reliability: str = "reliable",
    durability: str = "transient_local",
    depth: int = 1,
) -> QoSProfile:
    return QoSProfile(
        reliability=_parse_reliability(reliability),
        durability=_parse_durability(durability),
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
    )


def _image_to_cv_bgr(msg: Image) -> np.ndarray:
    encoding = (msg.encoding or "").lower()

    if encoding in ("rgb8", "bgr8"):
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if encoding == "rgb8":
            return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        return frame

    if encoding in ("rgba8", "bgra8"):
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 4)
        if encoding == "rgba8":
            return cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

    if encoding in ("mono8", "8uc1"):
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    raise ValueError(f"unsupported image encoding: {msg.encoding!r}")


def encode_rgb_image(msg: Image, jpeg_quality: int) -> CompressedImage:
    frame = _image_to_cv_bgr(msg)
    quality = max(1, min(100, int(jpeg_quality)))
    ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        raise ValueError("failed to JPEG-encode image")

    out = CompressedImage()
    out.header = msg.header
    out.format = f"{msg.encoding}; jpeg compressed bgr8"
    out.data = encoded.tobytes()
    return out


class ImageRepublisher(Node):
    def __init__(
        self,
        in_topic: str,
        out_topic: str,
        jpeg_quality: int,
        qos_depth: int,
        input_reliability: str,
        input_durability: str,
    ):
        super().__init__("openflex_image_republisher")
        self._out_topic = out_topic
        self._jpeg_quality = jpeg_quality
        input_qos = make_input_qos(
            reliability=input_reliability,
            durability=input_durability,
            depth=qos_depth,
        )
        output_qos = make_sensor_stream_qos(qos_depth)
        self._pub = self.create_publisher(CompressedImage, out_topic, output_qos)
        self._sub = self.create_subscription(Image, in_topic, self._on_image, input_qos)
        self._frames = 0
        self.get_logger().info(
            "republishing raw image %s -> %s as JPEG, input_qos=%s/%s output_qos=best_effort/volatile depth=%d quality=%d"
            % (in_topic, out_topic, input_reliability, input_durability, qos_depth, jpeg_quality)
        )

    def _on_image(self, msg: Image) -> None:
        try:
            self._pub.publish(encode_rgb_image(msg, self._jpeg_quality))
            self._frames += 1
            if self._frames % 150 == 0:
                self.get_logger().info("published %d compressed frames on %s" % (self._frames, self._out_topic))
        except Exception as exc:
            self.get_logger().error("failed to republish compressed image: %s" % exc)


def parse_cli_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Republish raw Image as JPEG CompressedImage")
    parser.add_argument("--in-topic", required=True)
    parser.add_argument("--out-topic", required=True)
    parser.add_argument("--jpeg-quality", type=int, default=90)
    parser.add_argument("--qos-depth", type=int, default=1)
    parser.add_argument("--input-reliability", choices=("reliable", "best_effort"), default="reliable")
    parser.add_argument("--input-durability", choices=("transient_local", "volatile"), default="transient_local")
    return parser.parse_args(remove_ros_args(args=argv)[1:])


def main() -> None:
    args = parse_cli_args()

    rclpy.init()
    node = ImageRepublisher(
        args.in_topic,
        args.out_topic,
        args.jpeg_quality,
        args.qos_depth,
        args.input_reliability,
        args.input_durability,
    )
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
