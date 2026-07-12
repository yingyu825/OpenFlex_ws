#!/usr/bin/env python3
"""Smoke tests for Ros2Camera diagnostic helpers."""

from __future__ import annotations

import importlib.util
import sys
import time
from pathlib import Path

import numpy as np


def _load_module():
    if "ros2_camera_under_test" in sys.modules:
        return sys.modules["ros2_camera_under_test"]
    path = (
        Path(__file__).parents[1]
        / "lerobot_robot_openflex_follower_ros2"
        / "lerobot_robot_openflex_follower_ros2"
        / "ros2_camera.py"
    )
    spec = importlib.util.spec_from_file_location("ros2_camera_under_test", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_frame_status_reports_missing_and_age() -> None:
    module = _load_module()
    camera = module.Ros2Camera(
        module.Ros2CameraConfig(image_topic="/test/color/image", fps=15, width=2, height=2)
    )

    missing = camera.get_frame_status()
    assert missing["has_frame"] is False
    assert missing["frame_seq"] == 0
    assert missing["frame_age_ms"] is None

    with camera._lock:
        camera._latest_frame = np.zeros((2, 2, 3), dtype=np.uint8)
        camera._latest_frame_time_s = time.perf_counter() - 0.12
        camera._frame_seq = 7

    status = camera.get_frame_status()
    assert status["has_frame"] is True
    assert status["frame_seq"] == 7
    assert status["frame_age_ms"] is not None
    assert 50.0 <= status["frame_age_ms"] <= 250.0


def test_last_async_read_info_defaults_to_empty() -> None:
    module = _load_module()
    camera = module.Ros2Camera(
        module.Ros2CameraConfig(image_topic="/test/color/image", fps=15, width=2, height=2)
    )

    assert camera.get_last_async_read_info() == {}


if __name__ == "__main__":
    test_frame_status_reports_missing_and_age()
    test_last_async_read_info_defaults_to_empty()
    print("ok")
