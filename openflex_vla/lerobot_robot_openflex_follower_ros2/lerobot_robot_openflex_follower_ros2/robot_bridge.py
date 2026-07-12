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

import logging
import math
import os
import sys
import time
from functools import cached_property
from typing import Any

import numpy as np
from lerobot.cameras.configs import ColorMode, Cv2Rotation
from geometry_msgs.msg import PoseStamped
from lerobot.cameras.camera import Camera
from lerobot.robots import Robot
from lerobot.robots.utils import ensure_safe_goal_position
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError
from nav_msgs.msg import Path

from .config import OpenFlexFollowerRos2Config
from .ros2_camera import Ros2Camera, Ros2CameraConfig
from .ros2_interface import OpenFlexRos2Interface
from .schema import (
    CameraConfigData,
    Schema,
    camera_config_cameras,
    camera_config_path,
    camera_schema,
    enabled,
    field_enabled,
    get_in,
    load_camera_config,
    load_schema,
    schema_name,
    schema_path,
)

logger = logging.getLogger(__name__)


class ActionSmoother:
    """Exponential Moving Average (EMA) smoother with maximum delta constraint."""
    def __init__(self, alpha: float = 0.3, max_delta: float = 0.05):
        if not 0.0 < alpha <= 1.0:
            raise ValueError(f"alpha must be in (0, 1], got {alpha}")
        if max_delta <= 0.0:
            raise ValueError(f"max_delta must be positive, got {max_delta}")
        self.alpha = alpha
        self.max_delta = max_delta
        self.last_action: np.ndarray | None = None

    def smooth(self, action: np.ndarray) -> np.ndarray:
        """Apply EMA smoothing and delta limiting to action."""
        if self.last_action is None:
            self.last_action = action.copy()
            return action
        smoothed = self.alpha * action + (1.0 - self.alpha) * self.last_action
        delta = smoothed - self.last_action
        delta = np.clip(delta, -self.max_delta, self.max_delta)
        smoothed = self.last_action + delta
        self.last_action = smoothed
        return smoothed

    def reset(self) -> None:
        """Reset smoother state."""
        self.last_action = None


def _is_lerobot_replay_process() -> bool:
    return any("lerobot-replay" in arg or "lerobot_replay" in arg for arg in sys.argv)


def _is_policy_inference_mode() -> bool:
    """Check if running a policy-driven record/replay process."""
    argv = " ".join(sys.argv)
    if (
        "lerobot-record" in argv
        or "lerobot_record" in argv
        or "lerobot-replay" in argv
        or "lerobot_replay" in argv
    ):
        return any("--policy.path" in arg or "--policy.pretrained_path" in arg for arg in sys.argv)
    return False


def _truthy_env(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in {"1", "true", "yes", "on"}


def _format_camera_timing_value(value: Any) -> str:
    if value is None:
        return "none"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return f"{value:.1f}"
    return str(value)


def _format_camera_timing_line(
    *,
    cam_key: str,
    topic: str,
    status: str,
    read_ms: float,
    info: dict[str, Any],
) -> str:
    parts = [
        f"[CAMERA_TIMING] camera={cam_key}",
        f"topic={topic}",
        f"status={status}",
        f"read_ms={read_ms:.1f}",
    ]
    for key in (
        "timeout_ms",
        "wait_ms",
        "got_event",
        "has_frame",
        "frame_seq",
        "frame_age_ms",
        "has_depth",
        "depth_seq",
        "depth_age_ms",
    ):
        if key in info:
            parts.append(f"{key}={_format_camera_timing_value(info[key])}")
    return " ".join(parts)


def _parse_disabled_cameras() -> set[str]:
    raw = os.environ.get("OPENFLEX_DISABLED_CAMERAS")
    if raw is None and _is_lerobot_replay_process():
        raw = "head,right_wrist,left_wrist,base"
    raw = raw or ""
    return {item.strip() for item in raw.split(",") if item.strip()}


def _camera_warmup_enabled() -> bool:
    raw = os.environ.get("OPENFLEX_CAMERA_WARMUP")
    if raw is None:
        return not _is_lerobot_replay_process()
    return raw.lower() not in {"0", "false", "no"}


def make_cameras(camera_configs: dict[str, Any]) -> dict[str, Camera]:
    """创建相机实例，支持 Ros2Camera 和 LeRobot 内置相机类型。"""
    cameras: dict[str, Camera] = {}
    disabled_cameras = _parse_disabled_cameras()

    for key, cfg in camera_configs.items():
        if key in disabled_cameras:
            logger.info("Camera %s disabled by OPENFLEX_DISABLED_CAMERAS", key)
            continue
        if isinstance(cfg, Ros2CameraConfig):
            cameras[key] = Ros2Camera(cfg)
        else:
            from lerobot.cameras.utils import make_cameras_from_configs
            cameras[key] = make_cameras_from_configs({key: cfg})[key]

    return cameras


class OpenFlexFollowerRos2(Robot):
    """OpenFlex whole-body robot controlled via ROS 2 topics.

    Supports bimanual arms, head, lift, and swerve-drive base.
    Each subsystem can be enabled/disabled via config flags:
      - Arms: always enabled (left + right, 8 joints each)
      - Head: config.ros2.enable_head (yaw + pitch, 2 joints)
      - Lift: config.ros2.enable_lift (1 velocity scalar)
      - Base: config.ros2.enable_base (base path trajectory by default)

    Observations:
      - per-joint positions from /joint_states
      - base velocity and pose from /odom (when enable_base)
      - camera frames (if configured)

    Actions:
      - arm/head joint positions, lift command, and base path trajectory
    """

    config_class = OpenFlexFollowerRos2Config
    name = "openarmx_follower_ros2"

    def __init__(self, config: OpenFlexFollowerRos2Config):
        super().__init__(config)
        self._schema: Schema | None = load_schema(config.schema_config)
        self._camera_config: CameraConfigData | None = load_camera_config(config.camera_config)
        self._camera_rgb_enabled: dict[str, bool] = {}
        self._camera_depth_enabled: dict[str, bool] = {}
        if (
            config.skip_send_action
            and _is_lerobot_replay_process()
            and not _truthy_env("OPENFLEX_REPLAY_DRY_RUN")
        ):
            logger.warning(
                "Overriding skip_send_action=False for lerobot-replay so dataset actions are sent. "
                "Set OPENFLEX_REPLAY_DRY_RUN=1 to keep skip_send_action=True."
            )
            config.skip_send_action = False
        self._apply_schema_config(config)
        self.config = config
        self.ros2 = OpenFlexRos2Interface(config.ros2)
        self.cameras = make_cameras(config.cameras)

        # Build observation and action joint lists. Without schema_config, these
        # collapse to the legacy behavior.
        self._obs_left_joint_names = (
            config.ros2.left_joint_names if self._observation_component_enabled(("arms", "left"), "positions") else []
        )
        self._obs_right_joint_names = (
            config.ros2.right_joint_names if self._observation_component_enabled(("arms", "right"), "positions") else []
        )
        self._obs_arm_joint_names = self._obs_left_joint_names + self._obs_right_joint_names
        self._act_left_joint_names = (
            config.ros2.left_joint_names if self._action_component_enabled(("arms", "left"), "positions") else []
        )
        self._act_right_joint_names = (
            config.ros2.right_joint_names if self._action_component_enabled(("arms", "right"), "positions") else []
        )
        self._act_arm_joint_names = self._act_left_joint_names + self._act_right_joint_names
        self._arm_joint_names = self._obs_arm_joint_names
        self._head_joint_names = config.ros2.head_joint_names if config.ros2.enable_head else []
        self._obs_head_joint_names = (
            config.ros2.head_joint_names if self._observation_component_enabled(("head",), "positions") else []
        )
        self._act_head_joint_names = (
            config.ros2.head_joint_names if self._action_component_enabled(("head",), "positions") else []
        )
        self._lift_joint_name = config.ros2.lift_joint_name if config.ros2.enable_lift else None
        self._obs_lift_position_enabled = self._observation_component_enabled(("lift",), "position")
        self._obs_lift_velocity_enabled = self._observation_component_enabled(("lift",), "velocity")
        self._obs_lift_joint_name = (
            config.ros2.lift_joint_name
            if self._obs_lift_position_enabled or self._obs_lift_velocity_enabled
            else None
        )
        self._act_lift_velocity_enabled = self._action_component_enabled(("lift",), "velocity")
        self._act_lift_joint_name = (
            config.ros2.lift_joint_name if self._act_lift_velocity_enabled else None
        )
        self._lift_action_suffix = config.ros2.lift_action_suffix
        if self._lift_action_suffix not in {"pos", "vel"}:
            raise ValueError(
                f"Unsupported lift_action_suffix={self._lift_action_suffix!r}. Expected 'pos' or 'vel'."
            )

        self._odom_origin: dict[str, float] | None = None
        self._pending_odom_origin_reason: str | None = None
        self._base_gate_origin: tuple[float, float, float] | None = None
        self._base_gate_seen_motion = False
        self._base_gate_released = False
        self._base_gate_last_log_time = 0.0
        self._base_action_mode = str(config.ros2.base_action_mode).lower()
        self._base_trajectory_points = int(config.ros2.base_trajectory_points)
        self._base_path_coordinate_mode = str(config.ros2.base_path_coordinate_mode).lower()
        self._validate_base_config()
        self._camera_retry_after: dict[str, float] = {}
        self._camera_log_throttle_s = 2.0
        self._camera_retry_backoff_s = 2.0
        self._camera_log_times: dict[tuple[str, str], float] = {}
        self._camera_timing_enabled = _truthy_env("OPENFLEX_CAMERA_TIMING")

        # Action smoother for arm joints (reduces jitter from model inference)
        # Only enabled during policy inference (not during teleoperation recording)
        self._arm_smoother: ActionSmoother | None = None
        if not config.skip_send_action and _is_policy_inference_mode() and self._act_arm_joint_names:
            # alpha=0.3: 30% new action, 70% previous (good balance)
            # max_delta=0.05: ~2.9 degrees max change per step at 15Hz
            self._arm_smoother = ActionSmoother(alpha=0.3, max_delta=0.05)
            logger.info("Arm action smoother enabled: alpha=0.3, max_delta=0.05 rad/step")

        # All joints whose states come from /joint_states
        self._all_state_joint_names = list(self._obs_arm_joint_names)
        if self._obs_head_joint_names:
            self._all_state_joint_names.extend(self._obs_head_joint_names)
        if self._obs_lift_joint_name:
            self._all_state_joint_names.append(self._obs_lift_joint_name)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _yaw_from_orientation(q: Any) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _apply_schema_config(self, config: OpenFlexFollowerRos2Config) -> None:
        if self._schema is None:
            return

        loaded_path = schema_path(self._schema)
        if loaded_path:
            config.schema_config = loaded_path
        logger.info(
            "Loaded OpenFlex schema_config for follower: %s (%s)",
            loaded_path,
            schema_name(self._schema) or "unnamed",
        )
        if self._camera_config is not None:
            loaded_camera_path = camera_config_path(self._camera_config)
            if loaded_camera_path:
                config.camera_config = loaded_camera_path
            logger.info("Loaded OpenFlex camera_config for follower: %s", loaded_camera_path)

        chassis_obs = ("observations", "chassis")
        lio_pose_enabled = enabled(self._schema, chassis_obs + ("lio_pose",), False)
        lio_vel_enabled = enabled(self._schema, chassis_obs + ("lio_velocity",), False)
        map_pose_enabled = enabled(self._schema, chassis_obs + ("map_pose",), False)
        fk_vel_enabled = enabled(self._schema, chassis_obs + ("fk_velocity",), False)
        imu_enabled = enabled(self._schema, chassis_obs + ("imu",), False)
        chassis_velocity_action = enabled(
            self._schema, ("actions", "chassis", "velocity"), False
        )

        if lio_pose_enabled:
            topic = get_in(self._schema, chassis_obs + ("lio_pose", "topic"), None)
            if topic:
                config.ros2.odom_topic = str(topic)
        if lio_vel_enabled:
            topic = get_in(self._schema, chassis_obs + ("lio_velocity", "topic"), None)
            if topic:
                if lio_pose_enabled and str(topic) != str(config.ros2.odom_topic):
                    logger.warning(
                        "lio_pose.topic (%s) and lio_velocity.topic (%s) differ; using %s",
                        config.ros2.odom_topic,
                        topic,
                        config.ros2.odom_topic,
                    )
                else:
                    config.ros2.odom_topic = str(topic)

        config.ros2.enable_base = bool(
            lio_pose_enabled or lio_vel_enabled or chassis_velocity_action
        )
        config.ros2.enable_map_pose = bool(map_pose_enabled)
        config.ros2.enable_fk_odom = bool(fk_vel_enabled)
        config.ros2.enable_imu = bool(imu_enabled)
        if map_pose_enabled:
            config.ros2.map_frame = str(
                get_in(self._schema, chassis_obs + ("map_pose", "map_frame"), config.ros2.map_frame)
            )
            config.ros2.base_frame = str(
                get_in(self._schema, chassis_obs + ("map_pose", "base_frame"), config.ros2.base_frame)
            )
        if fk_vel_enabled:
            config.ros2.fk_odom_topic = str(
                get_in(self._schema, chassis_obs + ("fk_velocity", "topic"), config.ros2.fk_odom_topic)
            )
        if imu_enabled:
            config.ros2.imu_topic = str(
                get_in(self._schema, chassis_obs + ("imu", "topic"), config.ros2.imu_topic)
            )

        config.ros2.enable_head = bool(
            enabled(self._schema, ("observations", "head"), False)
            or enabled(self._schema, ("actions", "head"), False)
        )
        config.ros2.enable_lift = bool(
            enabled(self._schema, ("observations", "lift"), False)
            or enabled(self._schema, ("actions", "lift"), False)
        )

        if chassis_velocity_action:
            config.ros2.base_action_mode = "twist"
            command_topic = get_in(
                self._schema,
                ("actions", "chassis", "velocity", "command_topic"),
                config.ros2.cmd_vel_topic,
            )
            config.ros2.cmd_vel_topic = str(command_topic)

        schema_cameras = camera_schema(self._schema)
        if schema_cameras:
            config.cameras = self._build_schema_cameras(config.cameras, schema_cameras)

        if not config.cameras:
            os.environ.setdefault("OPENFLEX_CAMERA_WARMUP", "0")

    def _build_schema_cameras(
        self,
        current: dict[str, Any],
        schema_cameras: dict[str, Any],
    ) -> dict[str, Any]:
        cameras: dict[str, Any] = {}
        for key, cam_schema in schema_cameras.items():
            if not isinstance(cam_schema, dict):
                continue
            cam_enabled = bool(cam_schema.get("enabled", False))
            rgb_enabled = cam_enabled and bool(cam_schema.get("rgb", False))
            depth_enabled = cam_enabled and bool(cam_schema.get("depth", False))
            self._camera_rgb_enabled[key] = rgb_enabled
            self._camera_depth_enabled[key] = depth_enabled
            if not cam_enabled or not (rgb_enabled or depth_enabled):
                continue

            base_cfg = current.get(key)
            if not isinstance(base_cfg, Ros2CameraConfig):
                base_cfg = Ros2CameraConfig()
            hw_cameras = camera_config_cameras(self._camera_config)
            hw_cfg = hw_cameras.get(key, {}) if isinstance(hw_cameras, dict) else {}
            if hw_cfg is None:
                hw_cfg = {}
            if not isinstance(hw_cfg, dict):
                raise ValueError(f"Camera config for {key!r} must be a mapping")
            defaults = get_in(self._camera_config, ("defaults",), {})
            if not isinstance(defaults, dict):
                defaults = {}

            def cam_value(name: str, default: Any) -> Any:
                return hw_cfg.get(name, defaults.get(name, default))

            if depth_enabled and not rgb_enabled:
                logger.warning(
                    "Camera %s has depth=true but rgb=false. The current ROS2 camera "
                    "reader still needs an RGB topic to manage the camera connection.",
                    key,
                )

            cameras[key] = Ros2CameraConfig(
                image_topic=str(cam_value("rgb_topic", base_cfg.image_topic)),
                depth_topic=str(
                    cam_value("depth_compressed_topic", f"{cam_value('depth_topic', base_cfg.depth_topic)}/compressedDepth")
                    if bool(cam_value("depth_use_compressed", getattr(base_cfg, "depth_use_compressed", False)))
                    else cam_value("depth_topic", base_cfg.depth_topic)
                ),
                use_compressed=bool(cam_value("use_compressed", base_cfg.use_compressed)),
                jpeg_quality=int(cam_value("jpeg_quality", base_cfg.jpeg_quality)),
                fps=int(cam_value("fps", base_cfg.fps)),
                width=int(cam_value("width", base_cfg.width)),
                height=int(cam_value("height", base_cfg.height)),
                color_mode=ColorMode.RGB,
                use_depth=depth_enabled,
                depth_use_compressed=bool(
                    cam_value("depth_use_compressed", getattr(base_cfg, "depth_use_compressed", False))
                ),
                depth_near_mm=float(cam_value("depth_near_mm", base_cfg.depth_near_mm)),
                depth_far_mm=float(cam_value("depth_far_mm", base_cfg.depth_far_mm)),
                depth_visualization_channels=int(
                    cam_value("depth_visualization_channels", base_cfg.depth_visualization_channels)
                ),
                rotation=Cv2Rotation.NO_ROTATION,
                qos_reliability=str(cam_value("qos_reliability", base_cfg.qos_reliability)),
                queue_size=int(cam_value("queue_size", base_cfg.queue_size)),
            )
        return cameras

    def _observation_component_enabled(self, path: tuple[str, ...], field: str) -> bool:
        if self._schema is None:
            if path == ("head",):
                return bool(self.config.ros2.enable_head)
            if path == ("lift",):
                return bool(self.config.ros2.enable_lift)
            return True
        schema_path_parts = ("observations",) + path
        return bool(
            enabled(self._schema, schema_path_parts, False)
            and get_in(self._schema, schema_path_parts + (field,), False)
        )

    def _action_component_enabled(self, path: tuple[str, ...], field: str) -> bool:
        if self._schema is None:
            if path == ("head",):
                return bool(self.config.ros2.enable_head)
            if path == ("lift",):
                return bool(self.config.ros2.enable_lift)
            return True
        schema_path_parts = ("actions",) + path
        return bool(
            enabled(self._schema, schema_path_parts, False)
            and get_in(self._schema, schema_path_parts + (field,), False)
        )

    def _schema_chassis_obs_enabled(self, name: str) -> bool:
        return enabled(self._schema, ("observations", "chassis", name), False)

    def _schema_chassis_action_velocity_enabled(self) -> bool:
        return enabled(self._schema, ("actions", "chassis", "velocity"), False)

    def _validate_base_config(self) -> None:
        if not self.config.ros2.enable_base:
            return
        if self._base_action_mode not in {"twist", "pose", "trajectory"}:
            raise ValueError(
                "Unsupported base_action_mode="
                f"{self._base_action_mode!r}; expected twist, pose, or trajectory"
            )
        if self._base_path_coordinate_mode not in {"base_delta", "episode_local"}:
            raise ValueError(
                "Unsupported base_path_coordinate_mode="
                f"{self._base_path_coordinate_mode!r}; expected base_delta or episode_local"
            )
        if self._base_action_mode in {"pose", "trajectory"}:
            if not str(self.config.ros2.odom_topic).strip():
                raise ValueError("Base pose/trajectory mode requires ros2.odom_topic")
            if not str(self.config.ros2.base_path_frame_id).strip():
                raise ValueError("Base pose/trajectory mode requires ros2.base_path_frame_id")
            if (
                self._base_path_coordinate_mode == "base_delta"
                and str(self.config.ros2.base_path_frame_id) != "odom"
            ):
                raise ValueError(
                    "base_delta actions are converted to odom-frame Path poses; "
                    "set ros2.base_path_frame_id='odom'"
                )
        if self._base_action_mode == "trajectory" and self._base_trajectory_points < 1:
            raise ValueError("base_trajectory_points must be >= 1")

    def get_base_vla_metadata(self) -> dict[str, Any]:
        """Return the base VLA wiring used for consistency checks/logging."""
        return {
            "role": "follower",
            "enable_base": bool(self.config.ros2.enable_base),
            "schema_config": schema_path(self._schema),
            "camera_config": camera_config_path(self._camera_config),
            "odom_topic": str(self.config.ros2.odom_topic),
            "relative_odom": bool(self.config.relative_odom),
            "base_action_mode": self._base_action_mode,
            "base_trajectory_points": self._base_trajectory_points,
            "base_path_coordinate_mode": self._base_path_coordinate_mode,
            "base_path_topic": str(self.config.ros2.base_path_topic),
            "base_path_frame_id": str(self.config.ros2.base_path_frame_id),
            "cmd_vel_topic": str(self.config.ros2.cmd_vel_topic),
            "skip_send_action": bool(self.config.skip_send_action),
        }

    def _wait_for_odom(self, timeout_s: float) -> bool:
        if not self.config.ros2.enable_base or timeout_s <= 0.0:
            return True

        t0 = time.time()
        while True:
            if self.ros2.get_odom_pose() is not None:
                return True
            if time.time() - t0 > timeout_s:
                logger.warning(
                    "Timed out waiting for odom on %s; base observation will use zeros until odom arrives",
                    self.config.ros2.odom_topic,
                )
                return False
            time.sleep(float(self.config.odom_wait_poll_interval_s))

    def _capture_odom_origin(self, reason: str) -> bool:
        if not (self.config.ros2.enable_base and self.config.relative_odom):
            return False

        odom_pose = self.ros2.get_odom_pose()
        if odom_pose is None:
            self._pending_odom_origin_reason = reason
            logger.warning("Cannot capture odom origin for %s: odom not available yet", reason)
            return False

        self._odom_origin = dict(odom_pose)
        self._pending_odom_origin_reason = None
        logger.info(
            "Captured odom origin for %s at x=%.3f y=%.3f theta=%.3f",
            reason,
            self._odom_origin["odom_x"],
            self._odom_origin["odom_y"],
            self._odom_origin["odom_theta"],
        )
        return True

    def _get_episode_relative_odom(self) -> dict[str, float] | None:
        odom_pose = self.ros2.get_odom_pose()
        if odom_pose is None:
            return None

        if not self.config.relative_odom:
            return odom_pose

        if self._pending_odom_origin_reason is not None:
            self._capture_odom_origin(self._pending_odom_origin_reason)

        if self._odom_origin is None:
            self._capture_odom_origin("lazy")

        if self._odom_origin is None:
            return None

        dx = odom_pose["odom_x"] - self._odom_origin["odom_x"]
        dy = odom_pose["odom_y"] - self._odom_origin["odom_y"]
        theta0 = self._odom_origin["odom_theta"]
        cos_theta0 = math.cos(theta0)
        sin_theta0 = math.sin(theta0)
        return {
            "odom_x": cos_theta0 * dx + sin_theta0 * dy,
            "odom_y": -sin_theta0 * dx + cos_theta0 * dy,
            "odom_theta": self._normalize_angle(odom_pose["odom_theta"] - theta0),
        }

    def _episode_relative_to_odom_frame(
        self,
        x_rel: float,
        y_rel: float,
        theta_rel: float,
    ) -> tuple[float, float, float]:
        if self.config.relative_odom and self._odom_origin is not None:
            theta0 = self._odom_origin["odom_theta"]
            cos_theta0 = math.cos(theta0)
            sin_theta0 = math.sin(theta0)
            x = self._odom_origin["odom_x"] + cos_theta0 * x_rel - sin_theta0 * y_rel
            y = self._odom_origin["odom_y"] + sin_theta0 * x_rel + cos_theta0 * y_rel
            theta = self._normalize_angle(theta0 + theta_rel)
            return x, y, theta
        return x_rel, y_rel, theta_rel

    def _base_delta_to_odom_frame(
        self,
        dx: float,
        dy: float,
        dtheta: float,
        odom_pose: dict[str, float] | None = None,
    ) -> tuple[float, float, float]:
        if odom_pose is None:
            odom_pose = self.ros2.get_odom_pose()
        if odom_pose is None:
            raise ValueError(
                f"Base odom pose is not available on {self.config.ros2.odom_topic}; "
                "cannot convert base-delta action to odom frame."
            )

        theta0 = odom_pose["odom_theta"]
        cos_theta0 = math.cos(theta0)
        sin_theta0 = math.sin(theta0)
        x = odom_pose["odom_x"] + cos_theta0 * dx - sin_theta0 * dy
        y = odom_pose["odom_y"] + sin_theta0 * dx + cos_theta0 * dy
        theta = self._normalize_angle(theta0 + dtheta)
        return x, y, theta

    def _reset_base_replay_gate(self) -> None:
        self._base_gate_origin = None
        self._base_gate_seen_motion = False
        self._base_gate_released = False
        self._base_gate_last_log_time = 0.0

    def _base_replay_gate_allows_non_base(self, path: Path | None) -> bool:
        if (
            not self.config.base_replay_gate_non_base_until_base_reached
            or self.config.skip_send_action
            or self._base_action_mode not in {"pose", "trajectory"}
        ):
            return True
        if self._base_gate_released:
            return True
        if path is None or not path.poses:
            return False

        odom_pose = self.ros2.get_odom_pose()
        base_velocity = self.ros2.get_base_velocity()
        if odom_pose is None or base_velocity is None:
            return False

        if self._base_gate_origin is None:
            self._base_gate_origin = (
                odom_pose["odom_x"],
                odom_pose["odom_y"],
                odom_pose["odom_theta"],
            )

        goal = path.poses[-1].pose
        goal_yaw = self._yaw_from_orientation(goal.orientation)
        origin_x, origin_y, origin_yaw = self._base_gate_origin
        goal_motion_xy = math.hypot(goal.position.x - origin_x, goal.position.y - origin_y)
        goal_motion_yaw = abs(self._normalize_angle(goal_yaw - origin_yaw))
        if (
            goal_motion_xy >= float(self.config.base_replay_gate_min_motion_xy)
            or goal_motion_yaw >= float(self.config.base_replay_gate_min_motion_yaw)
        ):
            self._base_gate_seen_motion = True

        if self.config.base_replay_gate_require_base_motion and not self._base_gate_seen_motion:
            self._log_base_replay_gate(
                "waiting for base motion target before releasing non-base replay"
            )
            return False

        xy_error = math.hypot(
            goal.position.x - odom_pose["odom_x"],
            goal.position.y - odom_pose["odom_y"],
        )
        yaw_error = abs(self._normalize_angle(goal_yaw - odom_pose["odom_theta"]))
        linear_speed = math.hypot(base_velocity["x.vel"], base_velocity["y.vel"])
        angular_speed = abs(base_velocity["theta.vel"])
        ready = (
            xy_error <= float(self.config.base_replay_gate_xy_tolerance)
            and yaw_error <= float(self.config.base_replay_gate_yaw_tolerance)
            and linear_speed <= float(self.config.base_replay_gate_linear_speed)
            and angular_speed <= float(self.config.base_replay_gate_angular_speed)
        )
        if ready:
            self._base_gate_released = True
            logger.info(
                "Base replay gate released: xy_error=%.3f yaw_error=%.1fdeg v=%.3f wz=%.3f",
                xy_error,
                math.degrees(yaw_error),
                linear_speed,
                angular_speed,
            )
            return True

        self._log_base_replay_gate(
            "holding non-base replay until base settles: "
            f"xy_error={xy_error:.3f} yaw_error={math.degrees(yaw_error):.1f}deg "
            f"v={linear_speed:.3f} wz={angular_speed:.3f}"
        )
        return False

    def _log_base_replay_gate(self, message: str) -> None:
        now = time.monotonic()
        if now - self._base_gate_last_log_time >= float(self.config.base_replay_gate_log_period_s):
            logger.info(message)
            self._base_gate_last_log_time = now

    @staticmethod
    def _pose_stamped(frame_id: str, stamp: Any, x: float, y: float, theta: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        half = 0.5 * float(theta)
        pose.pose.orientation.z = math.sin(half)
        pose.pose.orientation.w = math.cos(half)
        return pose

    def _base_path_action_keys(self) -> list[str]:
        if self._base_action_mode == "pose":
            if self._base_path_coordinate_mode == "base_delta":
                return ["base_target_dx", "base_target_dy", "base_target_dtheta"]
            return ["base_target_x", "base_target_y", "base_target_theta"]
        if self._base_action_mode == "trajectory":
            keys: list[str] = []
            for i in range(self._base_trajectory_points):
                if self._base_path_coordinate_mode == "base_delta":
                    keys.extend([
                        f"base_path_{i:02d}_dx",
                        f"base_path_{i:02d}_dy",
                        f"base_path_{i:02d}_dtheta",
                    ])
                else:
                    keys.extend([
                        f"base_path_{i:02d}_x",
                        f"base_path_{i:02d}_y",
                        f"base_path_{i:02d}_theta",
                    ])
            return keys
        return []

    @staticmethod
    def _require_action_keys(action: dict[str, float], keys: list[str], context: str) -> None:
        missing = [key for key in keys if key not in action]
        if missing:
            raise ValueError(f"Missing {context} action key(s): {missing}")

    def _build_base_path_from_action(self, action: dict[str, float]) -> Path:
        stamp = self.ros2.now_msg()
        frame_id = str(self.config.ros2.base_path_frame_id)
        path = Path()
        path.header.stamp = stamp
        path.header.frame_id = frame_id

        base_delta_odom_pose: dict[str, float] | None = None
        if self._base_path_coordinate_mode == "base_delta":
            base_delta_odom_pose = self.ros2.get_odom_pose()
            if base_delta_odom_pose is None:
                raise ValueError(
                    f"Base odom pose is not available on {self.config.ros2.odom_topic}; "
                    "cannot convert base-delta action to odom frame."
                )

        if (
            self._base_path_coordinate_mode == "episode_local"
            and self.config.relative_odom
            and self._odom_origin is None
        ):
            self._capture_odom_origin("send_action")
            if self._odom_origin is None:
                raise ValueError(
                    f"Base odom pose is not available on {self.config.ros2.odom_topic}; "
                    "cannot convert episode-relative base path to odom frame."
                )

        if self._base_action_mode == "pose":
            self._require_action_keys(action, self._base_path_action_keys(), "base pose")
            if self._base_path_coordinate_mode == "base_delta":
                dx = float(action["base_target_dx"])
                dy = float(action["base_target_dy"])
                dtheta = float(action["base_target_dtheta"])
                x, y, theta = self._base_delta_to_odom_frame(
                    dx, dy, dtheta, base_delta_odom_pose
                )
            else:
                x_rel = float(action["base_target_x"])
                y_rel = float(action["base_target_y"])
                theta_rel = float(action["base_target_theta"])
                x, y, theta = self._episode_relative_to_odom_frame(x_rel, y_rel, theta_rel)
            path.poses.append(self._pose_stamped(frame_id, stamp, x, y, theta))
            return path

        if self._base_action_mode == "trajectory":
            self._require_action_keys(action, self._base_path_action_keys(), "base trajectory")
            for i in range(self._base_trajectory_points):
                if self._base_path_coordinate_mode == "base_delta":
                    dx = float(action[f"base_path_{i:02d}_dx"])
                    dy = float(action[f"base_path_{i:02d}_dy"])
                    dtheta = float(action[f"base_path_{i:02d}_dtheta"])
                    x, y, theta = self._base_delta_to_odom_frame(
                        dx, dy, dtheta, base_delta_odom_pose
                    )
                else:
                    x_rel = float(action[f"base_path_{i:02d}_x"])
                    y_rel = float(action[f"base_path_{i:02d}_y"])
                    theta_rel = float(action[f"base_path_{i:02d}_theta"])
                    x, y, theta = self._episode_relative_to_odom_frame(x_rel, y_rel, theta_rel)
                path.poses.append(self._pose_stamped(frame_id, stamp, x, y, theta))
            return path

        raise ValueError(
            "Unsupported base_action_mode="
            f"{self._base_action_mode!r}; expected twist, pose, or trajectory"
        )

    def _stop_base(self) -> None:
        if self._base_action_mode == "twist":
            self.ros2.send_cmd_vel(0.0, 0.0, 0.0)
            return

        empty_path = Path()
        empty_path.header.stamp = self.ros2.now_msg()
        empty_path.header.frame_id = str(self.config.ros2.base_path_frame_id)
        # Best-effort DDS can drop the final message if the node is destroyed
        # immediately after replay. Send a short burst so the bridge reliably
        # cancels the active Nav2 goal and stops the base.
        for _ in range(5):
            self.ros2.send_base_path(empty_path)
            time.sleep(0.02)

    def _make_empty_camera_frame(self, cfg: Any, *, channels: int = 3) -> Any:
        return np.zeros((cfg.height, cfg.width, channels), dtype=np.uint8)

    def _log_camera_issue(self, cam_key: str, issue: str, level: int, message: str) -> None:
        now = time.time()
        throttle_key = (cam_key, issue)
        if now - self._camera_log_times.get(throttle_key, 0.0) >= self._camera_log_throttle_s:
            logger.log(level, message)
            self._camera_log_times[throttle_key] = now

    def _log_camera_timing(
        self,
        *,
        cam_key: str,
        cam: Any,
        status: str,
        read_ms: float,
        info: dict[str, Any],
    ) -> None:
        if not self._camera_timing_enabled:
            return
        topic = getattr(getattr(cam, "config", None), "image_topic", "")
        logger.info(
            _format_camera_timing_line(
                cam_key=cam_key,
                topic=str(topic),
                status=status,
                read_ms=read_ms,
                info=info,
            )
        )

    def begin_episode(self) -> None:
        self._capture_odom_origin("begin_episode")
        self._reset_base_replay_gate()
        if self._arm_smoother is not None:
            self._arm_smoother.reset()

    def begin_reset(self) -> None:
        if self.config.relative_odom:
            self._odom_origin = None
            self._pending_odom_origin_reason = "reset"
        self._reset_base_replay_gate()
        if self._arm_smoother is not None:
            self._arm_smoother.reset()

    def _get_canonical_lift_action_key(self) -> str | None:
        if not self._act_lift_joint_name:
            return None
        return f"{self._act_lift_joint_name}.{self._lift_action_suffix}"

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        ft: dict[str, type | tuple] = {}

        # Arm joints: pos, vel, torque (48 floats)
        for j in self._obs_arm_joint_names:
            ft[f"{j}.pos"] = float
            #ft[f"{j}.vel"] = float
            #ft[f"{j}.torque"] = float

        # Head joint positions (2 floats, if enabled)
        for j in self._obs_head_joint_names:
            ft[f"{j}.pos"] = float

        # Lift: pos + vel (2 floats, if enabled)
        if self._obs_lift_joint_name:
            if self._obs_lift_position_enabled:
                ft[f"{self._obs_lift_joint_name}.pos"] = float
            if self._obs_lift_velocity_enabled:
                ft[f"{self._obs_lift_joint_name}.vel"] = float

        # Chassis odometry: body-frame twist + episode-relative pose.
        if self._schema is not None:
            if self._schema_chassis_obs_enabled("lio_pose"):
                if field_enabled(self._schema, ("observations", "chassis", "lio_pose"), "x"):
                    ft["chassis.lio_odom_x"] = float
                if field_enabled(self._schema, ("observations", "chassis", "lio_pose"), "y"):
                    ft["chassis.lio_odom_y"] = float
                if field_enabled(self._schema, ("observations", "chassis", "lio_pose"), "theta"):
                    ft["chassis.lio_odom_theta"] = float
            if self._schema_chassis_obs_enabled("lio_velocity"):
                if field_enabled(self._schema, ("observations", "chassis", "lio_velocity"), "vx"):
                    ft["chassis.lio_vx"] = float
                if field_enabled(self._schema, ("observations", "chassis", "lio_velocity"), "vy"):
                    ft["chassis.lio_vy"] = float
                if field_enabled(self._schema, ("observations", "chassis", "lio_velocity"), "wz"):
                    ft["chassis.lio_wz"] = float
            if self._schema_chassis_obs_enabled("map_pose"):
                if field_enabled(self._schema, ("observations", "chassis", "map_pose"), "x"):
                    ft["chassis.map_x"] = float
                if field_enabled(self._schema, ("observations", "chassis", "map_pose"), "y"):
                    ft["chassis.map_y"] = float
                if field_enabled(self._schema, ("observations", "chassis", "map_pose"), "theta"):
                    ft["chassis.map_theta"] = float
            if self._schema_chassis_obs_enabled("fk_velocity"):
                if field_enabled(self._schema, ("observations", "chassis", "fk_velocity"), "vx"):
                    ft["chassis.fk_vx"] = float
                if field_enabled(self._schema, ("observations", "chassis", "fk_velocity"), "vy"):
                    ft["chassis.fk_vy"] = float
                if field_enabled(self._schema, ("observations", "chassis", "fk_velocity"), "wz"):
                    ft["chassis.fk_wz"] = float
            if self._schema_chassis_obs_enabled("imu"):
                for key in (
                    "angular_vel_x",
                    "angular_vel_y",
                    "angular_vel_z",
                    "linear_acc_x",
                    "linear_acc_y",
                    "linear_acc_z",
                ):
                    if field_enabled(self._schema, ("observations", "chassis", "imu"), key):
                        ft[f"chassis.imu_{key}"] = float
        elif self.config.ros2.enable_base:
            ft["x.vel"] = float
            ft["y.vel"] = float
            ft["theta.vel"] = float
            ft["odom_x"] = float
            ft["odom_y"] = float
            ft["odom_theta"] = float

        # Cameras
        for cam_key in self.cameras:
            cfg = self.config.cameras[cam_key]
            rgb_enabled = self._camera_rgb_enabled.get(cam_key, True)
            depth_enabled = self._camera_depth_enabled.get(
                cam_key,
                isinstance(cfg, Ros2CameraConfig) and cfg.use_depth,
            )
            if rgb_enabled:
                ft[cam_key] = (cfg.height, cfg.width, 3)
            if isinstance(cfg, Ros2CameraConfig) and depth_enabled:
                ft[f"{cam_key}_depth"] = (cfg.height, cfg.width, cfg.depth_visualization_channels)

        return ft

    @cached_property
    def action_features(self) -> dict[str, type]:
        ft: dict[str, type] = {}

        # Arm positions (16)
        for j in self._act_arm_joint_names:
            ft[f"{j}.pos"] = float

        # Head positions (2, if enabled)
        for j in self._act_head_joint_names:
            ft[f"{j}.pos"] = float

        # Lift command scalar. Canonical key defaults to `<lift_joint>.vel`,
        # while send_action() still accepts the legacy `<lift_joint>.pos`.
        if self._act_lift_joint_name:
            canonical_key = self._get_canonical_lift_action_key()
            if canonical_key:
                ft[canonical_key] = float

        if self._schema is not None:
            if self._schema_chassis_action_velocity_enabled():
                if field_enabled(self._schema, ("actions", "chassis", "velocity"), "vx"):
                    ft["chassis.kin_vx"] = float
                if field_enabled(self._schema, ("actions", "chassis", "velocity"), "vy"):
                    ft["chassis.kin_vy"] = float
                if field_enabled(self._schema, ("actions", "chassis", "velocity"), "wz"):
                    ft["chassis.kin_wz"] = float
        elif self.config.ros2.enable_base:
            if self._base_action_mode == "twist":
                ft["base_vx"] = float
                ft["base_vy"] = float
                ft["base_wz"] = float
            elif self._base_action_mode in {"pose", "trajectory"}:
                for key in self._base_path_action_keys():
                    ft[key] = float
            else:
                raise ValueError(
                    "Unsupported base_action_mode="
                    f"{self._base_action_mode!r}; expected twist, pose, or trajectory"
                )

        return ft

    def _has_active_connection(self) -> bool:
        return self.ros2.is_connected or any(cam.is_connected for cam in self.cameras.values())

    def _wait_for_joint_states(self, timeout_s: float = 5.0) -> None:
        if not self._all_state_joint_names:
            return

        t0 = time.time()
        missing = list(self._all_state_joint_names)
        while True:
            positions = self.ros2.get_joint_positions(self._all_state_joint_names)
            if positions is not None:
                missing = [j for j in self._all_state_joint_names if j not in positions]
                if not missing:
                    return

            if time.time() - t0 > timeout_s:
                raise TimeoutError(f"Timed out waiting for joint_states. Missing joints: {missing}")

            time.sleep(0.05)

    def _disconnect_components(self) -> None:
        # Stop base before disconnecting so the robot does not keep moving if
        # cleanup happens during a partial startup failure.
        if self.config.ros2.enable_base and self.ros2.is_connected:
            try:
                self._stop_base()
            except Exception:
                logger.exception("Failed to stop base during disconnect")

        # Zero the lift command on cleanup when the velocity controller is active.
        if self._lift_joint_name and self.ros2.is_connected:
            try:
                self.ros2.send_lift_command(0.0)
            except Exception:
                logger.exception("Failed to stop lift during disconnect")

        for cam_key, cam in self.cameras.items():
            if not cam.is_connected:
                continue
            try:
                cam.disconnect()
            except Exception:
                logger.exception("Failed to disconnect camera %s", cam_key)

        if self.ros2.is_connected:
            try:
                self.ros2.disconnect()
            except Exception:
                logger.exception("Failed to disconnect ROS 2 interface")

    @property
    def is_connected(self) -> bool:
        return self.ros2.is_connected and all(cam.is_connected for cam in self.cameras.values())

    def connect(self, calibrate: bool = True) -> None:
        if self._has_active_connection():
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self._camera_retry_after.clear()
        self._camera_log_times.clear()
        try:
            warmup_cameras = _camera_warmup_enabled()
            for cam in self.cameras.values():
                if isinstance(cam, Ros2Camera):
                    cam.connect(warmup=warmup_cameras)
                else:
                    cam.connect()
            self.ros2.connect()

            self.configure()
            self._wait_for_joint_states(timeout_s=5.0)
            self._wait_for_odom(float(self.config.odom_wait_timeout_s))
        except Exception:
            self._disconnect_components()
            raise

    @property
    def is_calibrated(self) -> bool:
        return True

    def calibrate(self) -> None:
        return

    def configure(self) -> None:
        return

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        obs: dict[str, Any] = {}

        # --- Joint states (pos/vel/torque) ---
        states: dict[str, dict[str, float]] = {}
        if self._all_state_joint_names:
            maybe_states = self.ros2.get_joint_states(self._all_state_joint_names)
            if maybe_states is None:
                raise ValueError("Joint state is not available yet.")
            states = maybe_states

            missing = [j for j in self._all_state_joint_names if j not in states]
            if missing:
                raise ValueError(f"Missing joints in joint_states: {missing}")

        # Arm joints: pos, vel, torque
        for j in self._obs_arm_joint_names:
            s = states[j]
            obs[f"{j}.pos"] = s["pos"]
            #obs[f"{j}.vel"] = s["vel"]
            #obs[f"{j}.torque"] = s["torque"]

        # Head joints: pos only
        for j in self._obs_head_joint_names:
            obs[f"{j}.pos"] = states[j]["pos"]

        # Lift: pos + vel
        if self._obs_lift_joint_name:
            s = states[self._obs_lift_joint_name]
            if self._obs_lift_position_enabled:
                obs[f"{self._obs_lift_joint_name}.pos"] = s["pos"]
            if self._obs_lift_velocity_enabled:
                obs[f"{self._obs_lift_joint_name}.vel"] = s["vel"]

        # --- Base odometry from odom twist + pose ---
        if self._schema is not None:
            self._add_schema_chassis_observation(obs)
        elif self.config.ros2.enable_base:
            base_vel = self.ros2.get_base_velocity()
            if base_vel is None:
                logger.warning("Odom twist not available yet, using zero base velocities")
                obs["x.vel"] = 0.0
                obs["y.vel"] = 0.0
                obs["theta.vel"] = 0.0
            else:
                obs.update(base_vel)

            odom_pose = self._get_episode_relative_odom()
            if odom_pose is None:
                logger.warning("Odom pose not available yet, using zero base pose")
                obs["odom_x"] = 0.0
                obs["odom_y"] = 0.0
                obs["odom_theta"] = 0.0
            else:
                obs.update(odom_pose)

        # --- Cameras ---
        for cam_key, cam in self.cameras.items():
            cfg = self.config.cameras[cam_key]
            rgb_ok = False
            rgb_enabled = self._camera_rgb_enabled.get(cam_key, True)
            depth_enabled = self._camera_depth_enabled.get(
                cam_key,
                isinstance(cfg, Ros2CameraConfig) and cfg.use_depth,
            )
            if rgb_enabled:
                if (
                    isinstance(cam, Ros2Camera)
                    and not cam.has_received_frame()
                    and time.time() < self._camera_retry_after.get(cam_key, 0.0)
                ):
                    read_start_s = time.perf_counter()
                    obs[cam_key] = self._make_empty_camera_frame(cfg)
                    self._log_camera_timing(
                        cam_key=cam_key,
                        cam=cam,
                        status="backoff_empty",
                        read_ms=(time.perf_counter() - read_start_s) * 1000.0,
                        info=cam.get_frame_status(),
                    )
                else:
                    read_start_s = time.perf_counter()
                    try:
                        obs[cam_key] = cam.async_read(timeout_ms=300)
                        rgb_ok = True
                        self._camera_retry_after.pop(cam_key, None)
                        self._log_camera_timing(
                            cam_key=cam_key,
                            cam=cam,
                            status="ok",
                            read_ms=(time.perf_counter() - read_start_s) * 1000.0,
                            info=cam.get_last_async_read_info() if isinstance(cam, Ros2Camera) else {},
                        )
                    except Exception as e:
                        cached_frame = cam.get_cached_frame() if isinstance(cam, Ros2Camera) else None
                        if cached_frame is not None:
                            obs[cam_key] = cached_frame
                            rgb_ok = True
                            self._log_camera_timing(
                                cam_key=cam_key,
                                cam=cam,
                                status="cached",
                                read_ms=(time.perf_counter() - read_start_s) * 1000.0,
                                info=cam.get_last_async_read_info(),
                            )
                            self._log_camera_issue(
                                cam_key,
                                "rgb_cached",
                                logging.WARNING,
                                f"Camera {cam_key} timed out; reusing cached frame: {e}",
                            )
                        else:
                            self._camera_retry_after[cam_key] = time.time() + self._camera_retry_backoff_s
                            self._log_camera_timing(
                                cam_key=cam_key,
                                cam=cam,
                                status="missing_empty",
                                read_ms=(time.perf_counter() - read_start_s) * 1000.0,
                                info=(
                                    cam.get_last_async_read_info()
                                    if isinstance(cam, Ros2Camera)
                                    else {}
                                ),
                            )
                            self._log_camera_issue(
                                cam_key,
                                "rgb_missing",
                                logging.ERROR,
                                f"Failed to read camera {cam_key}: {e}",
                            )
                            obs[cam_key] = self._make_empty_camera_frame(cfg)

            if isinstance(cfg, Ros2CameraConfig) and depth_enabled:
                depth_key = f"{cam_key}_depth"
                if rgb_enabled and not rgb_ok and isinstance(cam, Ros2Camera) and not cam.has_received_depth():
                    obs[depth_key] = self._make_empty_camera_frame(
                        cfg, channels=cfg.depth_visualization_channels
                    )
                    continue
                depth_read_start_s = time.perf_counter()
                try:
                    obs[depth_key] = cam.read_depth_visualization(timeout_ms=300)
                    self._log_camera_timing(
                        cam_key=f"{cam_key}_depth",
                        cam=cam,
                        status="ok",
                        read_ms=(time.perf_counter() - depth_read_start_s) * 1000.0,
                        info=cam.get_last_depth_read_info(),
                    )
                except Exception as e:
                    cached_depth = (
                        cam.get_cached_depth_visualization() if isinstance(cam, Ros2Camera) else None
                    )
                    if cached_depth is not None:
                        obs[depth_key] = cached_depth
                        self._log_camera_timing(
                            cam_key=f"{cam_key}_depth",
                            cam=cam,
                            status="cached",
                            read_ms=(time.perf_counter() - depth_read_start_s) * 1000.0,
                            info=cam.get_last_depth_read_info(),
                        )
                        self._log_camera_issue(
                            cam_key,
                            "depth_cached",
                            logging.WARNING,
                            f"Depth for camera {cam_key} timed out; reusing cached frame: {e}",
                        )
                    else:
                        self._log_camera_timing(
                            cam_key=f"{cam_key}_depth",
                            cam=cam,
                            status="missing_empty",
                            read_ms=(time.perf_counter() - depth_read_start_s) * 1000.0,
                            info=cam.get_last_depth_read_info(),
                        )
                        self._log_camera_issue(
                            cam_key,
                            "depth_missing",
                            logging.ERROR,
                            f"Failed to read depth for camera {cam_key}: {e}",
                        )
                        obs[depth_key] = self._make_empty_camera_frame(
                            cfg, channels=cfg.depth_visualization_channels
                        )

        return obs

    def _add_schema_chassis_observation(self, obs: dict[str, Any]) -> None:
        if self._schema_chassis_obs_enabled("lio_velocity"):
            base_vel = self.ros2.get_base_velocity()
            if base_vel is None:
                logger.warning("LIO odom twist not available yet, using zero lio velocities")
                vx = vy = wz = 0.0
            else:
                vx = float(base_vel["x.vel"])
                vy = float(base_vel["y.vel"])
                wz = float(base_vel["theta.vel"])
            if field_enabled(self._schema, ("observations", "chassis", "lio_velocity"), "vx"):
                obs["chassis.lio_vx"] = vx
            if field_enabled(self._schema, ("observations", "chassis", "lio_velocity"), "vy"):
                obs["chassis.lio_vy"] = vy
            if field_enabled(self._schema, ("observations", "chassis", "lio_velocity"), "wz"):
                obs["chassis.lio_wz"] = wz

        if self._schema_chassis_obs_enabled("lio_pose"):
            odom_pose = self._get_episode_relative_odom()
            if odom_pose is None:
                logger.warning("LIO odom pose not available yet, using zero lio pose")
                odom_pose = {"odom_x": 0.0, "odom_y": 0.0, "odom_theta": 0.0}
            if field_enabled(self._schema, ("observations", "chassis", "lio_pose"), "x"):
                obs["chassis.lio_odom_x"] = float(odom_pose["odom_x"])
            if field_enabled(self._schema, ("observations", "chassis", "lio_pose"), "y"):
                obs["chassis.lio_odom_y"] = float(odom_pose["odom_y"])
            if field_enabled(self._schema, ("observations", "chassis", "lio_pose"), "theta"):
                obs["chassis.lio_odom_theta"] = float(odom_pose["odom_theta"])

        if self._schema_chassis_obs_enabled("map_pose"):
            map_pose = self.ros2.get_map_pose()
            if map_pose is None:
                logger.warning("Map pose not available yet, using zero map pose")
                map_pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
            if field_enabled(self._schema, ("observations", "chassis", "map_pose"), "x"):
                obs["chassis.map_x"] = float(map_pose["x"])
            if field_enabled(self._schema, ("observations", "chassis", "map_pose"), "y"):
                obs["chassis.map_y"] = float(map_pose["y"])
            if field_enabled(self._schema, ("observations", "chassis", "map_pose"), "theta"):
                obs["chassis.map_theta"] = float(map_pose["theta"])

        if self._schema_chassis_obs_enabled("fk_velocity"):
            fk_vel = self.ros2.get_fk_velocity()
            if fk_vel is None:
                logger.warning("FK odom twist not available yet, using zero fk velocities")
                fk_vel = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
            if field_enabled(self._schema, ("observations", "chassis", "fk_velocity"), "vx"):
                obs["chassis.fk_vx"] = float(fk_vel["vx"])
            if field_enabled(self._schema, ("observations", "chassis", "fk_velocity"), "vy"):
                obs["chassis.fk_vy"] = float(fk_vel["vy"])
            if field_enabled(self._schema, ("observations", "chassis", "fk_velocity"), "wz"):
                obs["chassis.fk_wz"] = float(fk_vel["wz"])

        if self._schema_chassis_obs_enabled("imu"):
            imu = self.ros2.get_imu()
            if imu is None:
                logger.warning("IMU not available yet, using zero imu values")
                imu = {
                    "angular_vel_x": 0.0,
                    "angular_vel_y": 0.0,
                    "angular_vel_z": 0.0,
                    "linear_acc_x": 0.0,
                    "linear_acc_y": 0.0,
                    "linear_acc_z": 0.0,
                }
            for key, value in imu.items():
                if field_enabled(self._schema, ("observations", "chassis", "imu"), key):
                    obs[f"chassis.imu_{key}"] = float(value)

    def send_action(self, action: dict[str, float]) -> dict[str, float]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        sent: dict[str, float] = {}
        base_path_for_action: Path | None = None

        # --- Base first ---
        # Keep publishing base paths at the replay frame rate even when the
        # base-first gate is holding arm/head/lift commands.
        if self._schema is not None and self._schema_chassis_action_velocity_enabled():
            vx = float(action.get("chassis.kin_vx", 0.0))
            vy = float(action.get("chassis.kin_vy", 0.0))
            wz = float(action.get("chassis.kin_wz", 0.0))
            if not self.config.skip_send_action:
                self.ros2.send_cmd_vel(vx, vy, wz)
            sent["chassis.kin_vx"] = vx
            sent["chassis.kin_vy"] = vy
            sent["chassis.kin_wz"] = wz
        elif self.config.ros2.enable_base:
            if self._base_action_mode == "twist":
                vx = float(action.get("base_vx", action.get("x.vel", 0.0)))
                vy = float(action.get("base_vy", action.get("y.vel", 0.0)))
                vtheta = float(action.get("base_wz", action.get("theta.vel", 0.0)))
                if not self.config.skip_send_action:
                    self.ros2.send_cmd_vel(vx, vy, vtheta)
                sent["base_vx"] = vx
                sent["base_vy"] = vy
                sent["base_wz"] = vtheta
            elif self._base_action_mode in ("pose", "trajectory"):
                base_keys = self._base_path_action_keys()
                self._require_action_keys(action, base_keys, "base path")
                for key in base_keys:
                    sent[key] = float(action[key])
                if not self.config.skip_send_action:
                    base_path_for_action = self._build_base_path_from_action(action)
                    self.ros2.send_base_path(base_path_for_action)
            else:
                raise ValueError(
                    "Unsupported base_action_mode="
                    f"{self._base_action_mode!r}; expected twist, pose, or trajectory"
                )

        allow_non_base_send = self._base_replay_gate_allows_non_base(base_path_for_action)

        # --- Arms ---
        arm_goal = {k.removesuffix(".pos"): float(v) for k, v in action.items()
                     if k.endswith(".pos") and k.removesuffix(".pos") in self._act_arm_joint_names}
        missing_arm_joints = [j for j in self._act_arm_joint_names if j not in arm_goal]

        if self.config.skip_send_action or not allow_non_base_send:
            # Direct teleop mode: just record, don't send arm commands
            for j in self._act_arm_joint_names:
                sent[f"{j}.pos"] = arm_goal.get(j, 0.0)
        else:
            present = None
            if missing_arm_joints:
                present = self.ros2.get_joint_positions(self._act_arm_joint_names)
                if present is None:
                    raise ValueError(
                        "Joint state is not available yet; cannot fill missing arm action keys: "
                        f"{missing_arm_joints}"
                    )
                for j in missing_arm_joints:
                    arm_goal[j] = float(present[j])

            # Optional relative clipping
            if self.config.max_relative_target is not None:
                present = present or self.ros2.get_joint_positions(self._act_arm_joint_names)
                if present is None:
                    raise ValueError("Joint state is not available yet.")
                goal_present = {f"{j}.pos": (arm_goal[j], present[j]) for j in self._act_arm_joint_names}
                clipped = ensure_safe_goal_position(goal_present, self.config.max_relative_target)
                arm_goal = {k.removesuffix(".pos"): v for k, v in clipped.items()}

            if self._arm_smoother is not None and self._act_arm_joint_names:
                arm_array = np.array([arm_goal[j] for j in self._act_arm_joint_names], dtype=float)
                smoothed_array = self._arm_smoother.smooth(arm_array)
                for i, joint_name in enumerate(self._act_arm_joint_names):
                    arm_goal[joint_name] = float(smoothed_array[i])

            left_vec = [arm_goal[j] for j in self._act_left_joint_names]
            right_vec = [arm_goal[j] for j in self._act_right_joint_names]
            if self._act_left_joint_names:
                self.ros2.send_left_positions(left_vec)
            if self._act_right_joint_names:
                self.ros2.send_right_positions(right_vec)

            for j in self._act_arm_joint_names:
                sent[f"{j}.pos"] = arm_goal[j]

        # --- Head ---
        if self._act_head_joint_names:
            head_positions = [float(action.get(f"{j}.pos", 0.0)) for j in self._act_head_joint_names]
            if not self.config.skip_send_action and allow_non_base_send:
                self.ros2.send_head_positions(head_positions)
            for j, v in zip(self._act_head_joint_names, head_positions):
                sent[f"{j}.pos"] = v

        # --- Lift ---
        if self._act_lift_joint_name:
            canonical_key = self._get_canonical_lift_action_key()
            legacy_key = f"{self._act_lift_joint_name}.pos"
            if canonical_key in action:
                lift_command = float(action[canonical_key])
            elif legacy_key in action:
                lift_command = float(action[legacy_key])
            else:
                lift_command = 0.0
            if not self.config.skip_send_action and allow_non_base_send:
                self.ros2.send_lift_command(lift_command)
            sent[canonical_key] = lift_command

        return sent

    def disconnect(self) -> None:
        if not self._has_active_connection():
            raise DeviceNotConnectedError(f"{self} is not connected.")
        self._disconnect_components()
