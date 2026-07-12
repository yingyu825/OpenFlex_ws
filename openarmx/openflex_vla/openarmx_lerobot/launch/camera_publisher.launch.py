#!/usr/bin/env python3
# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
#
# To view a copy of this license, visit:
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

"""
相机 ROS2 发布节点启动文件。

在工控机上运行此 launch 文件，将相机的 RGB 图像和深度图通过 ROS2 话题发布。
其他设备（如 Jetson）可以通过订阅这些话题获取相机数据。

相机配置:
    - cam_left:  Intel RealSense D405 (左腕)
    - cam_right: Intel RealSense D405 (右腕)
    - cam_head:  Intel RealSense D435i (头部)
    - cam_base:  Intel RealSense D435 (底盘)

话题统一映射 (接收端使用统一格式，无需关心相机类型):
    原始图像话题:
    - /cam_left/color/image   (RGB 图像)
    - /cam_right/color/image
    - /cam_head/color/image
    - /cam_base/color/image

    压缩图像话题 (推荐用于 VLA 训练，节省带宽):
    - /cam_left/color/image/compressed   (JPEG 压缩)
    - /cam_right/color/image/compressed
    - /cam_head/color/image/compressed
    - /cam_base/color/image/compressed

    深度图话题:
    - /cam_left/depth/image
    - /cam_right/depth/image
    - /cam_head/depth/image
    - /cam_base/depth/image

使用方法:
    # 默认配置启动（只发布 RGB 原始和压缩图像）
    ros2 launch openarmx_lerobot camera_publisher.launch.py

    # 需要录制 schema 中的 depth=true 时，显式打开深度图
    ros2 launch openarmx_lerobot camera_publisher.launch.py enable_depth:=true

    # 使用自定义相机硬件配置
    ros2 launch openarmx_lerobot camera_publisher.launch.py \\
        camera_config:=/path/to/cameras_config.yaml

    # 自定义 JPEG 压缩质量 (1-100, 默认 90)
    ros2 launch openarmx_lerobot camera_publisher.launch.py jpeg_quality:=85

    # 确保所有设备使用相同的 ROS_DOMAIN_ID
    export ROS_DOMAIN_ID=42
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# ============================================================================
# D405 支持的分辨率和帧率配置 (RGB 和深度共用深度模块)
# ============================================================================
D405_SUPPORTED_PROFILES = {
    (1280, 720): [5, 15, 30],
    (848, 480): [5, 15, 30, 60, 90],
    (640, 480): [5, 15, 30, 60, 90],
    (640, 360): [5, 15, 30, 60, 90],
    (480, 270): [5, 15, 30, 60, 90],
    (424, 240): [5, 15, 30, 60, 90],
}

# ============================================================================
# D435 支持的分辨率和帧率配置 (RGB 和深度共用深度模块)
# ============================================================================
D435_SUPPORTED_PROFILES = {
    (1280, 720): [6, 15, 30],
    (848, 480): [6, 15, 30, 60, 90],
    (640, 480): [6, 15, 30, 60, 90],
    (640, 360): [6, 15, 30, 60, 90],
    (480, 270): [6, 15, 30, 60, 90],
    (424, 240): [6, 15, 30, 60, 90],
}


def _str_to_bool(raw: str) -> bool:
    return raw.strip().lower() in ("true", "1", "yes", "on")


def _openflex_vla_dir() -> Path:
    try:
        return Path(get_package_share_directory("openarmx_lerobot"))
    except Exception:
        return Path(__file__).resolve().parents[2]


def _user_camera_config_path() -> Path:
    return Path.home() / ".openflex" / "cameras_config.yaml"


def _camera_config_candidates(raw: str) -> list[Path]:
    path = Path(raw).expanduser()
    names = [path]
    if path.suffix not in {".yaml", ".yml"}:
        names.extend([path.with_suffix(".yaml"), path.with_suffix(".yml")])

    candidates: list[Path] = []
    for item in names:
        if item.is_absolute():
            candidates.append(item)
        else:
            candidates.extend([
                Path.cwd() / item,
                Path.home() / ".openflex" / item,
                _openflex_vla_dir() / "config" / "cameras" / item,
            ])
    return candidates


def _default_camera_config_path() -> str:
    user_config = _user_camera_config_path()
    if user_config.exists():
        return str(user_config)
    return str(_openflex_vla_dir() / "config" / "cameras" / "cameras_config.yaml")


def _resolve_camera_config_path(raw: str) -> Path:
    value = raw.strip() or _default_camera_config_path()
    for candidate in _camera_config_candidates(value):
        if candidate.exists():
            return candidate.resolve()
    return _camera_config_candidates(value)[0].resolve()


def _load_camera_config(raw: str) -> dict:
    path = _resolve_camera_config_path(raw)
    if not path.exists():
        raise FileNotFoundError(f"camera_config 不存在: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"camera_config 必须是 YAML mapping: {path}")
    version = int(data.get("version", 1))
    if version != 1:
        raise ValueError(f"camera_config version={version} 不支持，期望 version=1")
    data["_camera_config_path"] = str(path)
    return data


def _get_camera_cfg(camera_config: dict, key: str) -> dict:
    cameras = camera_config.get("cameras", {})
    if not isinstance(cameras, dict):
        raise ValueError("camera_config.cameras 必须是 mapping")
    cfg = cameras.get(key)
    if not isinstance(cfg, dict):
        raise ValueError(f"camera_config.cameras.{key} 缺失或不是 mapping")
    return cfg


def _cfg_value(camera_config: dict, cfg: dict, name: str, default=None):
    defaults = camera_config.get("defaults", {})
    if not isinstance(defaults, dict):
        defaults = {}
    return cfg.get(name, defaults.get(name, default))


def _launch_name(camera_config: dict, key: str) -> str:
    cfg = _get_camera_cfg(camera_config, key)
    return str(_cfg_value(camera_config, cfg, "launch_name", key))


def _raw_rgb_topic(camera_config: dict, cfg: dict, name: str) -> str:
    return str(_cfg_value(camera_config, cfg, "raw_rgb_topic", f"/{name}/color/image"))


def _rgb_topic(camera_config: dict, cfg: dict, name: str) -> str:
    return str(_cfg_value(camera_config, cfg, "rgb_topic", f"/{name}/color/image/compressed"))


def _depth_topic(camera_config: dict, cfg: dict, name: str) -> str:
    return str(_cfg_value(camera_config, cfg, "depth_topic", f"/{name}/depth/image"))


def _depth_compressed_topic(camera_config: dict, cfg: dict, name: str) -> str:
    return str(
        _cfg_value(
            camera_config,
            cfg,
            "depth_compressed_topic",
            f"{_depth_topic(camera_config, cfg, name)}/compressedDepth",
        )
    )


def _depth_use_compressed(camera_config: dict, cfg: dict) -> bool:
    return bool(_cfg_value(camera_config, cfg, "depth_use_compressed", False))


def _profile_from_cfg(camera_config: dict, cfg: dict) -> tuple[int, int, int, str]:
    width = int(_cfg_value(camera_config, cfg, "launch_width", _cfg_value(camera_config, cfg, "width", 424)))
    height = int(_cfg_value(camera_config, cfg, "launch_height", _cfg_value(camera_config, cfg, "height", 240)))
    fps = int(_cfg_value(camera_config, cfg, "launch_fps", _cfg_value(camera_config, cfg, "fps", 15)))
    return width, height, fps, f"{width}x{height}x{fps}"


def validate_d405_profile(width: int, height: int, fps: int) -> tuple[bool, str]:
    """验证 D405 配置是否支持。"""
    resolution = (width, height)
    if resolution not in D405_SUPPORTED_PROFILES:
        supported_res = ", ".join([f"{w}x{h}" for w, h in D405_SUPPORTED_PROFILES.keys()])
        return False, f"D405 不支持分辨率 {width}x{height}\n支持的分辨率: {supported_res}"
    supported_fps = D405_SUPPORTED_PROFILES[resolution]
    if fps not in supported_fps:
        return False, f"D405 在 {width}x{height} 下不支持帧率 {fps}\n支持的帧率: {supported_fps}"
    return True, f"D405 配置有效: {width}x{height}@{fps}fps"


def validate_d435_profile(width: int, height: int, fps: int) -> tuple[bool, str]:
    """验证 D435 配置是否支持。"""
    resolution = (width, height)
    if resolution not in D435_SUPPORTED_PROFILES:
        supported_res = ", ".join([f"{w}x{h}" for w, h in D435_SUPPORTED_PROFILES.keys()])
        return False, f"D435 不支持分辨率 {width}x{height}\n支持的分辨率: {supported_res}"
    supported_fps = D435_SUPPORTED_PROFILES[resolution]
    if fps not in supported_fps:
        return False, f"D435 在 {width}x{height} 下不支持帧率 {fps}\n支持的帧率: {supported_fps}"
    return True, f"D435 配置有效: {width}x{height}@{fps}fps"


def create_realsense_d405_node(
    name: str,
    cfg: dict,
    camera_config: dict,
    *,
    enable_depth: bool = False,
):
    """创建 RealSense D405 相机节点，统一话题名称。"""
    serial_str = f"_{cfg['serial_no']}"
    _, _, _, profile = _profile_from_cfg(camera_config, cfg)
    raw_rgb_topic = _raw_rgb_topic(camera_config, cfg, name)
    depth_topic = _depth_topic(camera_config, cfg, name)

    camera_params = {
        "serial_no": serial_str,
        "depth_module.depth_profile": profile,
        "depth_module.color_profile": profile,
        "enable_color": True,
        "enable_depth": enable_depth,
        "align_depth.enable": enable_depth,
        "enable_infra1": False,
        "enable_infra2": False,
        "enable_gyro": False,
        "enable_accel": False,
        "pointcloud.enable": False,
    }

    # D405 原始话题 → 统一话题
    remappings = [
        # Different RealSense builds may expose either image_raw or image_rect_raw
        # for the color stream. Remap both to the unified topic expected by
        # the LeRobot/OpenFlex config.
        (f"/{name}/{name}/color/image_raw", raw_rgb_topic),
        (f"/{name}/{name}/color/image_rect_raw", raw_rgb_topic),
        (f"/{name}/{name}/aligned_depth_to_color/image_raw", depth_topic),
    ]

    return Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        name=name,
        namespace=name,
        parameters=[camera_params],
        remappings=remappings,
        output="screen",
    )


def create_realsense_d435_node(name: str, cfg: dict, camera_config: dict, *,
                               enable_depth: bool = False):
    """创建 RealSense D435/D435i 相机节点，统一话题名称。"""
    serial_str = f"_{cfg['serial_no']}"
    _, _, _, profile = _profile_from_cfg(camera_config, cfg)
    enable_imu = bool(_cfg_value(camera_config, cfg, "enable_imu", False))
    raw_rgb_topic = _raw_rgb_topic(camera_config, cfg, name)
    depth_topic = _depth_topic(camera_config, cfg, name)

    camera_params = {
        "serial_no": serial_str,
        "depth_module.depth_profile": profile,
        "rgb_camera.color_profile": profile,
        "enable_color": True,
        "enable_depth": enable_depth,
        "align_depth.enable": enable_depth,
        "enable_infra1": False,
        "enable_infra2": False,
        "enable_gyro": enable_imu,
        "enable_accel": enable_imu,
        "pointcloud.enable": False,
    }

    # D435/D435i 原始话题 → 统一话题
    remappings = [
        (f"/{name}/{name}/color/image_raw", raw_rgb_topic),
        (f"/{name}/{name}/color/image_rect_raw", raw_rgb_topic),
        (f"/{name}/{name}/aligned_depth_to_color/image_raw", depth_topic),
    ]

    return Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        name=name,
        namespace=name,
        parameters=[camera_params],
        remappings=remappings,
        output="screen",
    )


def launch_setup(context, *args, **kwargs):
    """动态创建相机节点"""
    camera_config = _load_camera_config(LaunchConfiguration('camera_config').perform(context))
    camera_startup_spacing = max(
        0.0,
        float(LaunchConfiguration('camera_startup_spacing').perform(context)),
    )
    enable_depth = _str_to_bool(LaunchConfiguration('enable_depth').perform(context))

    # 校验 D405 配置
    log_actions = []
    log_actions.append(LogInfo(msg=f"[INFO] camera_config: {camera_config['_camera_config_path']}"))
    for cam_key in ("left_wrist", "right_wrist"):
        cam_cfg = _get_camera_cfg(camera_config, cam_key)
        cam_name = _launch_name(camera_config, cam_key)
        width, height, fps, _ = _profile_from_cfg(camera_config, cam_cfg)
        is_valid, message = validate_d405_profile(width, height, fps)
        if not is_valid:
            raise RuntimeError(
                f"\n{cam_key}/{cam_name} D405 配置校验失败！\n{message}\n"
                f"运行 'rs-enumerate-devices -c' 查看相机支持的配置。"
            )
        log_actions.append(LogInfo(msg=f"[INFO] {cam_key}/{cam_name} (D405): {message}"))

    # 校验头部 D435i 配置
    head_cfg = _get_camera_cfg(camera_config, "head")
    head_name = _launch_name(camera_config, "head")
    head_width, head_height, head_fps, _ = _profile_from_cfg(camera_config, head_cfg)
    is_valid, message = validate_d435_profile(head_width, head_height, head_fps)
    if not is_valid:
        raise RuntimeError(
            f"\nhead/{head_name} D435i 配置校验失败！\n{message}\n"
            f"运行 'rs-enumerate-devices -c' 查看相机支持的配置。"
        )
    log_actions.append(LogInfo(msg=f"[INFO] head/{head_name} (D435i): {message}"))

    # 校验 D435 配置
    base_cfg = _get_camera_cfg(camera_config, "base")
    base_name = _launch_name(camera_config, "base")
    base_width, base_height, base_fps, _ = _profile_from_cfg(camera_config, base_cfg)
    is_valid, message = validate_d435_profile(base_width, base_height, base_fps)
    if not is_valid:
        raise RuntimeError(
            f"\nbase/{base_name} D435 配置校验失败！\n{message}\n"
            f"运行 'rs-enumerate-devices -c' 查看相机支持的配置。"
        )
    log_actions.append(LogInfo(msg=f"[INFO] base/{base_name} (D435): {message}"))
    if enable_depth:
        log_actions.append(LogInfo(
            msg="[INFO] RealSense depth enabled. Publishing aligned raw depth on /cam_*/depth/image."
        ))
    else:
        log_actions.append(LogInfo(
            msg="[INFO] RealSense depth disabled. Use schemas with depth: false, or launch enable_depth:=true."
        ))

    # 创建相机节点
    cam_left_node = create_realsense_d405_node(
        _launch_name(camera_config, "left_wrist"),
        _get_camera_cfg(camera_config, "left_wrist"),
        camera_config,
        enable_depth=enable_depth,
    )
    cam_right_node = create_realsense_d405_node(
        _launch_name(camera_config, "right_wrist"),
        _get_camera_cfg(camera_config, "right_wrist"),
        camera_config,
        enable_depth=enable_depth,
    )
    cam_head_node = create_realsense_d435_node(
        _launch_name(camera_config, "head"),
        _get_camera_cfg(camera_config, "head"),
        camera_config,
        enable_depth=enable_depth,
    )
    cam_base_node = create_realsense_d435_node(
        _launch_name(camera_config, "base"),
        _get_camera_cfg(camera_config, "base"),
        camera_config,
        enable_depth=enable_depth,
    )

    # 获取 JPEG 压缩质量参数
    defaults = camera_config.get("defaults", {})
    if not isinstance(defaults, dict):
        defaults = {}
    jpeg_quality = int(defaults.get("jpeg_quality", 90))
    republish_specs = [
        (
            _launch_name(camera_config, key),
            _raw_rgb_topic(camera_config, _get_camera_cfg(camera_config, key), _launch_name(camera_config, key)),
            _rgb_topic(camera_config, _get_camera_cfg(camera_config, key), _launch_name(camera_config, key)),
        )
        for key in ("left_wrist", "right_wrist", "head", "base")
    ]
    depth_republish_specs = [
        (
            _launch_name(camera_config, key),
            _depth_topic(camera_config, _get_camera_cfg(camera_config, key), _launch_name(camera_config, key)),
            _depth_compressed_topic(camera_config, _get_camera_cfg(camera_config, key), _launch_name(camera_config, key)),
        )
        for key in ("left_wrist", "right_wrist", "head", "base")
        if _depth_use_compressed(camera_config, _get_camera_cfg(camera_config, key))
    ]

    # 创建 image_transport republish 节点，将原始图像转换为压缩图像
    # 这些节点订阅原始图像话题，发布压缩图像到 /compressed 子话题
    republish_nodes = [
        Node(
            package='image_transport',
            executable='republish',
            name=f'{cam_name}_republish',
            arguments=[
                'raw', 'compressed',
                '--ros-args',
                '--remap', f'in:={raw_rgb_topic}',
                '--remap', f'out/compressed:={rgb_topic}',
                '--param', f'compressed.jpeg_quality:={jpeg_quality}',
            ],
            output='log',
            condition=IfCondition(LaunchConfiguration('enable_compressed')),
        )
        for cam_name, raw_rgb_topic, rgb_topic in republish_specs
    ]
    depth_republish_nodes = [
        Node(
            package='image_transport',
            executable='republish',
            name=f'{cam_name}_depth_republish',
            arguments=[
                'raw', 'compressedDepth',
                '--ros-args',
                '--remap', f'in:={raw_depth_topic}',
                '--remap', f'out/compressedDepth:={compressed_depth_topic}',
            ],
            output='log',
            condition=IfCondition(LaunchConfiguration('enable_depth')),
        )
        for cam_name, raw_depth_topic, compressed_depth_topic in depth_republish_specs
    ]

    camera_nodes = [cam_left_node, cam_right_node, cam_head_node, cam_base_node]
    camera_actions = [
        TimerAction(
            period=camera_startup_spacing * index,
            actions=[node],
        )
        for index, node in enumerate(camera_nodes)
    ]
    republish_actions = [
        TimerAction(
            period=camera_startup_spacing * (len(camera_nodes) + index),
            actions=[node],
        )
        for index, node in enumerate(republish_nodes)
    ]
    depth_republish_actions = [
        TimerAction(
            period=camera_startup_spacing * (len(camera_nodes) + len(republish_nodes) + index),
            actions=[node],
        )
        for index, node in enumerate(depth_republish_nodes)
    ]

    if depth_republish_specs:
        log_actions.append(LogInfo(
            msg="[INFO] compressedDepth enabled by camera_config.depth_use_compressed=true."
        ))

    return log_actions + camera_actions + republish_actions + depth_republish_actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_config', default_value=_default_camera_config_path(),
                              description='OpenFlex 相机硬件配置 YAML，包含序列号、topic、分辨率、FPS、QoS 等'),
        DeclareLaunchArgument('enable_compressed', default_value='true',
                              description='是否启动 image_transport 压缩图像转发节点'),
        DeclareLaunchArgument('camera_startup_spacing', default_value='2.0',
                              description='RealSense/压缩节点错峰启动间隔秒数'),
        DeclareLaunchArgument('enable_depth', default_value='false',
                              description='是否启用 RealSense 深度图并发布 /cam_*/depth/image；默认关闭以降低 USB/DDS/Rerun 压力'),

        # 动态创建节点
        OpaqueFunction(function=launch_setup),
    ])
