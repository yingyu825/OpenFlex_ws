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

from lerobot.teleoperators.config import TeleoperatorConfig


@dataclass
class OpenFlexRos2TeleopInterfaceConfig:
    """ROS 2 wiring for the OpenFlex teleop feed."""

    namespace: str = ""  # Optional ROS namespace

    # Subscribe to the same topic that teleop_node publishes to (direct control mode)
    left_command_topic: str = "/left_forward_position_controller/commands"
    right_command_topic: str = "/right_forward_position_controller/commands"

    # Joint ordering for incoming commands (must match controller 'joints:' order)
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
    # Whole-body VR teleop publishes lift commands to the integrated velocity
    # controller topic.
    lift_command_topic: str = "/velocity_controller/commands"
    lift_joint_name: str = "lift_joint"
    # Canonical lift action key suffix exposed to LeRobot. Keep "pos" only
    # when an old dataset / policy requires the legacy action schema.
    lift_action_suffix: str = "vel"

    # --- Base ---
    cmd_vel_topic: str = "/cmd_vel"
    # Odometry used to convert VR base velocity labels into pose/path labels.
    odom_topic: str = "/fastlio2/lio_odom"

    # --- Feature switches ---
    enable_base: bool = False
    enable_head: bool = False
    enable_lift: bool = False
    # Require real teleop command topics to be alive. When True, the leader
    # refuses to silently fall back to /joint_states or fabricated zero
    # commands, and also treats stale arm/head commands as invalid.
    require_live_commands: bool = True
    # Whether non-arm command streams (head / lift / base) must also appear
    # before recording starts and remain required during recording.
    # When False, only left/right arm command streams are required; head falls
    # back to current joint_states, and lift/base fall back to zero command
    # until their teleop topics appear.
    require_non_arm_commands: bool = False
    # Whether both arm command streams must appear before recording starts.
    # When False, either left or right arm is sufficient to start recording,
    # and the other arm falls back to current joint_states until its command
    # stream appears.
    require_both_arm_commands: bool = False
    # Maximum allowed age for the latest received command message.
    command_timeout_s: float = 1.0
    # Maximum time to wait for the first required teleop streams to appear
    # during connect(). Set <= 0 to wait indefinitely for VR teleop startup.
    connect_timeout_s: float = 0.0
    # Base action schema:
    # - "pose": record one episode-local future odom target
    # - "trajectory": record a fixed short-horizon pose path in episode-local odom
    # - "twist": legacy velocity labels
    base_action_mode: str = "pose"
    base_trajectory_points: int = 8
    base_trajectory_dt: float = 0.2
    # Coordinate semantics for pose/trajectory labels:
    # - "episode_local": absolute future x/y/theta poses in the episode-local
    #   odom frame. This is the default schema used by the current ACT model.
    # - "base_delta": cumulative dx/dy/dtheta in the current base_link frame.
    base_path_coordinate_mode: str = "episode_local"

@TeleoperatorConfig.register_subclass("openflex_leader_ros2")
@TeleoperatorConfig.register_subclass("openarmx_leader_ros2")
@dataclass
class OpenFlexLeaderRos2Config(TeleoperatorConfig):
    """LeRobot TeleoperatorConfig for OpenFlex via ROS 2 VR command topics."""

    # Optional YAML schema shared with the follower. It controls the action
    # channel names generated by this teleoperator during recording.
    schema_config: str | None = None

    ros2: OpenFlexRos2TeleopInterfaceConfig = field(default_factory=OpenFlexRos2TeleopInterfaceConfig)
