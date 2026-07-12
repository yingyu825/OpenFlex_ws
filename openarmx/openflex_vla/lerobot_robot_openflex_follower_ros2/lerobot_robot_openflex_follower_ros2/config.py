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

from __future__ import annotations

from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.cameras.configs import ColorMode, Cv2Rotation
from lerobot.robots import RobotConfig

from .ros2_camera import Ros2CameraConfig


@dataclass
class OpenFlexRos2InterfaceConfig:
    """ROS 2 wiring for OpenFlex.

    OpenFlex uses ros2_control forward_command_controller topics like:
    - /left_forward_position_controller/commands
    - /right_forward_position_controller/commands

    and publishes joint states on /joint_states.
    """

    namespace: str = ""  # Optional ROS namespace

    joint_states_topic: str = "/joint_states"

    left_command_topic: str = "/left_forward_position_controller/commands"
    right_command_topic: str = "/right_forward_position_controller/commands"

    # Joint ordering for commands (must match controller 'joints:' order)
    left_joint_names: list[str] = field(
        default_factory=lambda: [
            "openarmx_left_joint1",
            "openarmx_left_joint2",
            "openarmx_left_joint3",
            "openarmx_left_joint4",
            "openarmx_left_joint5",
            "openarmx_left_joint6",
            "openarmx_left_joint7",
            "openarmx_left_finger_joint1",
        ]
    )
    right_joint_names: list[str] = field(
        default_factory=lambda: [
            "openarmx_right_joint1",
            "openarmx_right_joint2",
            "openarmx_right_joint3",
            "openarmx_right_joint4",
            "openarmx_right_joint5",
            "openarmx_right_joint6",
            "openarmx_right_joint7",
            "openarmx_right_finger_joint1",
        ]
    )

    # --- Head ---
    head_command_topic: str = "/head_forward_position_controller/commands"
    head_joint_names: list[str] = field(
        default_factory=lambda: [
            "openarmx_head_yaw_joint",
            "openarmx_head_pitch_joint",
        ]
    )

    # --- Lift ---
    # Integrated robot bringup keeps the velocity controller topic at
    # /velocity_controller/commands for VR / whole-body compatibility.
    lift_command_topic: str = "/velocity_controller/commands"
    lift_joint_name: str = "lift_joint"
    # Canonical lift action key suffix. "vel" matches the controller
    # semantics; set to "pos" to keep exact compatibility with old datasets.
    lift_action_suffix: str = "vel"

    # --- Base (swerve chassis) ---
    # Trajectory mode publishes VLA-predicted paths to base_path_topic. The
    # optional cmd_vel_topic is kept only for the legacy "twist" action mode.
    cmd_vel_topic: str = "/cmd_vel"
    base_path_topic: str = "/vla/base_path"
    odom_topic: str = "/fastlio2/lio_odom"
    base_path_frame_id: str = "odom"

    # --- Deprecated: low-level 4W4S wheel joints are no longer VLA observations ---
    # Kept only so older config files that still set these fields keep loading.
    steer_joint_names: list[str] = field(
        default_factory=lambda: [
            "fl_steering_joint",
            "fr_steering_joint",
            "bl_steering_joint",
            "br_steering_joint",
        ]
    )
    wheel_joint_names: list[str] = field(
        default_factory=lambda: [
            "fl_wheel_joint",
            "fr_wheel_joint",
            "bl_wheel_joint",
            "br_wheel_joint",
        ]
    )

    # --- Feature switches ---
    enable_base: bool = False
    enable_head: bool = False
    enable_lift: bool = False

    # Base action schema:
    # - "pose": policy outputs one base_target_x/y/theta future odom point
    # - "trajectory": policy outputs base_path_XX_x/y/theta pose sequence
    # - "twist": legacy velocity command
    base_action_mode: str = "pose"
    base_trajectory_points: int = 8
    # Coordinate semantics for pose/trajectory actions:
    # - "episode_local": action values are absolute future x/y/theta poses in
    #   the episode-local odom frame. This is the default schema used by the
    #   current openflex_right_base_path_pick_place_99 ACT model.
    # - "base_delta": cumulative dx/dy/dtheta in the current base_link frame.
    #   Keep this only for old delta-path datasets/policies.
    base_path_coordinate_mode: str = "episode_local"


@RobotConfig.register_subclass("openflex_follower_ros2")
@dataclass
class OpenFlexFollowerRos2Config(RobotConfig):
    """LeRobot RobotConfig for OpenFlex follower via ROS 2 topics."""

    # Safety: clip per-joint relative steps (radians). If None, no clipping.
    max_relative_target: float | dict[str, float] | None = None

    # Skip send_action (for direct teleop mode where teleop_node controls robot directly)
    # When True, lerobot only records data without sending commands to robot
    skip_send_action: bool = True

    # When enabled, odom_x/y/theta are reported in the episode-local frame.
    # The local origin is reset by begin_episode() in the patched local LeRobot
    # recorder, or lazily on first odom if no lifecycle hook is available.
    relative_odom: bool = True
    # Wait for odom before the first observation of each episode so recording
    # does not fail just because FAST-LIO2 publishes slightly later than
    # joint_states. Set to 0 to disable blocking waits.
    odom_wait_timeout_s: float = 5.0
    odom_wait_poll_interval_s: float = 0.05

    # Replay-only sequencing guard. When enabled, base paths are still sent on
    # every action frame, but arm/head/lift commands are held until the base has
    # actually moved and then settled at the current base path goal. This avoids
    # replaying manipulator motion early when the tracked chassis path is slower
    # than the recorded teleop cmd_vel.
    base_replay_gate_non_base_until_base_reached: bool = False
    base_replay_gate_require_base_motion: bool = True
    base_replay_gate_min_motion_xy: float = 0.20
    base_replay_gate_min_motion_yaw: float = 0.35
    base_replay_gate_xy_tolerance: float = 0.12
    base_replay_gate_yaw_tolerance: float = 0.18
    base_replay_gate_linear_speed: float = 0.06
    base_replay_gate_angular_speed: float = 0.08
    base_replay_gate_log_period_s: float = 1.0

    # cameras - 使用 ROS2 话题订阅相机 (支持跨设备网络传输)
    # 相机硬件连接在工控机上，通过 ROS2 DDS 发送图像到其他设备
    # 使用压缩图像话题 (CompressedImage) 大幅降低网络带宽占用
    # 话题由 camera_publisher.launch.py 统一映射，无需关心相机类型
    #   - cam_left / cam_right: Intel RealSense D405 (腕部)
    #   - cam_head: Intel RealSense D435i (头部)
    #   - cam_base: Intel RealSense D435 (底盘)
    cameras: dict[str, CameraConfig] = field(
        default_factory=lambda: {
            "right_wrist": Ros2CameraConfig(
                image_topic="/cam_right/color/image/compressed",
                depth_topic="/cam_right/depth/image",
                use_compressed=True,
                jpeg_quality=90,
                fps=15,
                width=320,
                height=240,
                color_mode=ColorMode.RGB,
                use_depth=False,
                depth_near_mm=70.0,
                depth_far_mm=1000.0,
                rotation=Cv2Rotation.NO_ROTATION,
                qos_reliability="reliable",
                queue_size=1,
            ),
            "left_wrist": Ros2CameraConfig(
                image_topic="/cam_left/color/image/compressed",
                depth_topic="/cam_left/depth/image",
                use_compressed=True,
                jpeg_quality=90,
                fps=15,
                width=320,
                height=240,
                color_mode=ColorMode.RGB,
                use_depth=False,
                depth_near_mm=70.0,
                depth_far_mm=1000.0,
                rotation=Cv2Rotation.NO_ROTATION,
                qos_reliability="reliable",
                queue_size=1,
            ),
            "head": Ros2CameraConfig(
                image_topic="/cam_head/color/image/compressed",
                depth_topic="/cam_head/depth/image",
                use_compressed=True,
                jpeg_quality=90,
                fps=15,
                width=640,
                height=480,
                color_mode=ColorMode.RGB,
                # Head camera is used as a scene-level RGB view by default.
                # Depth is disabled in camera_publisher.launch.py for the VLA
                # recording path to keep USB/network bandwidth predictable.
                use_depth=False,
                depth_near_mm=250.0,
                depth_far_mm=4000.0,
                rotation=Cv2Rotation.NO_ROTATION,
                qos_reliability="reliable",
                queue_size=1,
            ),
            "base": Ros2CameraConfig(
                image_topic="/cam_base/color/image/compressed",
                depth_topic="/cam_base/depth/image",
                use_compressed=True,
                jpeg_quality=90,
                fps=15,
                width=320,
                height=240,
                color_mode=ColorMode.RGB,
                use_depth=False,
                depth_near_mm=70.0,
                depth_far_mm=1000.0,
                rotation=Cv2Rotation.NO_ROTATION,
                qos_reliability="reliable",
                queue_size=1,
            ),
            # LiDAR BEV occupancy grid — Phase 3, uncomment when BEV publisher is ready
            # "lidar_bev": Ros2CameraConfig(
            #     image_topic="/lidar_bev/image/compressed",
            #     use_compressed=True,
            #     jpeg_quality=90,
            #     fps=15,
            #     width=200,
            #     height=200,
            #     color_mode=ColorMode.RGB,
            #     use_depth=False,
            #     rotation=Cv2Rotation.NO_ROTATION,
            #     qos_reliability="best_effort",
            #     queue_size=1,
            # ),
        }
    )

    ros2: OpenFlexRos2InterfaceConfig = field(default_factory=OpenFlexRos2InterfaceConfig)
