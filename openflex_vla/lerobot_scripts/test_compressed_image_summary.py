#!/usr/bin/env python3
"""Tests for compressed image diagnostic summary output."""

from __future__ import annotations

import importlib.util
from pathlib import Path


def _load_module():
    module_path = Path(__file__).with_name("test_compressed_image.py")
    spec = importlib.util.spec_from_file_location("compressed_image_tool", module_path)
    assert spec is not None
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_summary_warns_when_no_frames_received() -> None:
    module = _load_module()

    lines = module.format_summary_lines(
        topic="/cam_right/color/image/compressed",
        duration_s=10,
        total_frames=0,
    )

    summary = "\n".join(lines)
    assert "总接收帧数: 0" in summary
    assert "未收到图像" in summary
    assert "/cam_right/color/image/compressed" in summary


def test_summary_reports_average_fps_when_frames_received() -> None:
    module = _load_module()

    lines = module.format_summary_lines(
        topic="/cam_right/color/image/compressed",
        duration_s=10,
        total_frames=150,
    )

    summary = "\n".join(lines)
    assert "总接收帧数: 150" in summary
    assert "平均 FPS: 15.0" in summary
