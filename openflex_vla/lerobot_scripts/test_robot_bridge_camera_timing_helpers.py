#!/usr/bin/env python3
"""Smoke tests for OpenFlex robot bridge camera timing helpers."""

from __future__ import annotations

import sys
from pathlib import Path


def _load_module():
    package_root = (
        Path(__file__).parents[1]
        / "lerobot_robot_openflex_follower_ros2"
    )
    package_root_text = str(package_root)
    if package_root_text not in sys.path:
        sys.path.insert(0, package_root_text)
    import lerobot_robot_openflex_follower_ros2.robot_bridge as module

    return module


def test_format_camera_timing_line() -> None:
    module = _load_module()
    line = module._format_camera_timing_line(
        cam_key="left_wrist",
        topic="/cam_left/color/image/compressed",
        status="cached",
        read_ms=301.2,
        info={
            "timeout_ms": 300.0,
            "wait_ms": 300.9,
            "got_event": False,
            "has_frame": True,
            "frame_seq": 42,
            "frame_age_ms": 450.4,
        },
    )

    assert line.startswith("[CAMERA_TIMING] camera=left_wrist")
    assert "topic=/cam_left/color/image/compressed" in line
    assert "status=cached" in line
    assert "read_ms=301.2" in line
    assert "wait_ms=300.9" in line
    assert "got_event=false" in line
    assert "has_frame=true" in line
    assert "frame_seq=42" in line
    assert "frame_age_ms=450.4" in line


if __name__ == "__main__":
    test_format_camera_timing_line()
    print("ok")
