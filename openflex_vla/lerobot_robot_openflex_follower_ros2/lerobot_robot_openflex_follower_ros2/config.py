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


def _ros2_camera_config(
    image_topic: str,
    depth_topic: str,
    *,
    width: int,
    height: int,
    depth_near_mm: float = 70.0,
    depth_far_mm: float = 1000.0,
) -> Ros2CameraConfig:
    return Ros2CameraConfig(
        image_topic=image_topic,
        depth_topic=depth_topic,
        use_compressed=True,
        jpeg_quality=90,
        fps=15,
        width=width,
        height=height,
        color_mode=ColorMode.RGB,
        use_depth=False,
        depth_use_compressed=False,
        depth_near_mm=depth_near_mm,
        depth_far_mm=depth_far_mm,
        rotation=Cv2Rotation.NO_ROTATION,
        # Live camera streams should prefer freshness over guaranteed delivery.
        # Reliable QoS can backpressure image transport and stall async_read.
        qos_reliability="best_effort",
        queue_size=1,
    )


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
    map_frame: str = "map"
    base_frame: str = "base_link"
    fk_odom_topic: str = "/odom"
    imu_topic: str = "/livox/imu"
    enable_fk_odom: bool = False
    enable_imu: bool = False
    enable_map_pose: bool = False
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
@RobotConfig.register_subclass("openarmx_follower_ros2")
@dataclass
class OpenFlexFollowerRos2Config(RobotConfig):
    """LeRobot RobotConfig for OpenFlex follower via ROS 2 topics."""

    # Optional YAML schema that selects observation/action channels. When unset,
    # legacy CLI flags keep their existing behavior.
    schema_config: str | None = None
    # Optional YAML camera config with hardware serials, ROS topics, image
    # sizes, FPS, QoS, and depth visualization ranges.
    camera_config: str | None = None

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

    # Fallback camera defaults. With schema_config, robot_bridge.py rebuilds
    # this dict from camera_config YAML and uses these values only when the
    # camera_config file omits an optional field.
    cameras: dict[str, CameraConfig] = field(
        default_factory=lambda: {
            "right_wrist": _ros2_camera_config(
                "/cam_right/color/image/compressed",
                "/cam_right/depth/image",
                width=320,
                height=240,
            ),
            "left_wrist": _ros2_camera_config(
                "/cam_left/color/image/compressed",
                "/cam_left/depth/image",
                width=320,
                height=240,
            ),
            "head": _ros2_camera_config(
                "/cam_head/color/image/compressed",
                "/cam_head/depth/image",
                width=640,
                height=480,
                depth_near_mm=250.0,
                depth_far_mm=4000.0,
            ),
            "base": _ros2_camera_config(
                "/cam_base/color/image/compressed",
                "/cam_base/depth/image",
                width=320,
                height=240,
            ),
        }
    )

    ros2: OpenFlexRos2InterfaceConfig = field(default_factory=OpenFlexRos2InterfaceConfig)
