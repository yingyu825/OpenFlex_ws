#!/usr/bin/env python3
"""Tests for the OpenFlex image republisher."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image


def _load_module():
    package_root = Path(__file__).parents[1]
    package_root_text = str(package_root)
    if package_root_text not in sys.path:
        sys.path.insert(0, package_root_text)
    from openarmx_lerobot import image_republisher as module

    return module


def test_sensor_stream_qos_is_best_effort_depth_one() -> None:
    module = _load_module()

    qos = module.make_sensor_stream_qos(depth=1)

    assert qos.reliability == ReliabilityPolicy.BEST_EFFORT
    assert qos.durability == DurabilityPolicy.VOLATILE
    assert qos.depth == 1


def test_republisher_supports_reliable_transient_local_input_qos() -> None:
    module = _load_module()

    qos = module.make_input_qos(reliability="reliable", durability="transient_local", depth=3)

    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert qos.depth == 3


def test_rgb8_image_encodes_to_jpeg_compressed_message() -> None:
    module = _load_module()
    image = Image()
    image.header.frame_id = "cam_right_color"
    image.height = 2
    image.width = 2
    image.encoding = "rgb8"
    image.step = 6
    image.data = np.array(
        [
            [[255, 0, 0], [0, 255, 0]],
            [[0, 0, 255], [255, 255, 255]],
        ],
        dtype=np.uint8,
    ).tobytes()

    compressed = module.encode_rgb_image(image, jpeg_quality=90)

    assert compressed.header.frame_id == "cam_right_color"
    assert compressed.format == "rgb8; jpeg compressed bgr8"
    assert bytes(compressed.data).startswith(b"\xff\xd8")
    assert bytes(compressed.data).endswith(b"\xff\xd9")


def test_parse_cli_args_ignores_ros_launch_arguments() -> None:
    module = _load_module()

    args = module.parse_cli_args(
        [
            "openflex_image_republisher",
            "--in-topic",
            "/cam_right/color/image",
            "--out-topic",
            "/cam_right/color/image/compressed",
            "--jpeg-quality",
            "85",
            "--qos-depth",
            "1",
            "--input-reliability",
            "reliable",
            "--input-durability",
            "transient_local",
            "--ros-args",
            "-r",
            "__node:=cam_right_republish",
        ]
    )

    assert args.in_topic == "/cam_right/color/image"
    assert args.out_topic == "/cam_right/color/image/compressed"
    assert args.jpeg_quality == 85
    assert args.qos_depth == 1
    assert args.input_reliability == "reliable"
    assert args.input_durability == "transient_local"
