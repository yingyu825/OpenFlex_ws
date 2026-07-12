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
import time
from typing import Any

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.teleoperators.utils import TeleopEvents
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .config import OpenFlexLeaderRos2Config
from .ros2_interface import OpenFlexRos2TeleopInterface
from lerobot_robot_openflex_follower_ros2.schema import (
    Schema,
    enabled,
    field_enabled,
    get_in,
    load_schema,
    schema_name,
    schema_path,
)

logger = logging.getLogger(__name__)


class OpenFlexLeaderRos2(Teleoperator):
    """LeRobot teleoperator that consumes OpenFlex VR ROS 2 command topics.

    Captures full-body actions from VR teleop nodes:
    - Arms: from left/right forward_position_controller command topics
    - Head: from head forward_position_controller command topic
    - Lift: from /velocity_controller/commands
    - Base: VR /cmd_vel integrated into pose/path labels by default
    """

    config_class = OpenFlexLeaderRos2Config
    name = "openarmx_leader_ros2"

    def __init__(self, config: OpenFlexLeaderRos2Config):
        super().__init__(config)
        self._schema: Schema | None = load_schema(config.schema_config)
        self._apply_schema_config(config)
        self.config = config
        self.ros2 = OpenFlexRos2TeleopInterface(config.ros2)

        self._act_left_joint_names = (
            config.ros2.left_joint_names if self._action_component_enabled(("arms", "left"), "positions") else []
        )
        self._act_right_joint_names = (
            config.ros2.right_joint_names if self._action_component_enabled(("arms", "right"), "positions") else []
        )
        self._arm_joint_names = self._act_left_joint_names + self._act_right_joint_names
        self._head_joint_names = (
            config.ros2.head_joint_names if self._action_component_enabled(("head",), "positions") else []
        )
        self._lift_joint_name = (
            config.ros2.lift_joint_name if self._action_component_enabled(("lift",), "velocity") else None
        )
        self._lift_action_suffix = config.ros2.lift_action_suffix
        self._require_non_arm_commands = bool(config.ros2.require_non_arm_commands)
        self._require_both_arm_commands = bool(config.ros2.require_both_arm_commands)
        self._base_action_mode = str(config.ros2.base_action_mode).lower()
        self._base_trajectory_points = int(config.ros2.base_trajectory_points)
        self._base_trajectory_dt = float(config.ros2.base_trajectory_dt)
        self._base_path_coordinate_mode = str(config.ros2.base_path_coordinate_mode).lower()
        self._validate_base_config()
        if self._lift_action_suffix not in {"pos", "vel"}:
            raise ValueError(
                f"Unsupported lift_action_suffix={self._lift_action_suffix!r}. Expected 'pos' or 'vel'."
            )

    def _apply_schema_config(self, config: OpenFlexLeaderRos2Config) -> None:
        if self._schema is None:
            return

        loaded_path = schema_path(self._schema)
        if loaded_path:
            config.schema_config = loaded_path
        logger.info(
            "Loaded OpenFlex schema_config for teleop: %s (%s)",
            loaded_path,
            schema_name(self._schema) or "unnamed",
        )

        config.ros2.enable_head = enabled(self._schema, ("actions", "head"), False)
        config.ros2.enable_lift = enabled(self._schema, ("actions", "lift"), False)

        chassis_velocity_action = enabled(
            self._schema, ("actions", "chassis", "velocity"), False
        )
        config.ros2.enable_base = bool(chassis_velocity_action)
        if chassis_velocity_action:
            config.ros2.base_action_mode = "twist"
            source_topic = get_in(
                self._schema,
                ("actions", "chassis", "velocity", "source_topic"),
                config.ros2.cmd_vel_topic,
            )
            config.ros2.cmd_vel_topic = str(source_topic)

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
            if self._base_trajectory_dt <= 0.0:
                raise ValueError("base_trajectory_dt must be > 0 for base pose/trajectory labels")
        if self._base_action_mode == "trajectory" and self._base_trajectory_points < 1:
            raise ValueError("base_trajectory_points must be >= 1")

    def get_base_vla_metadata(self) -> dict[str, Any]:
        """Return the base VLA wiring used for consistency checks/logging."""
        return {
            "role": "leader",
            "enable_base": bool(self.config.ros2.enable_base),
            "schema_config": schema_path(self._schema),
            "odom_topic": str(self.config.ros2.odom_topic),
            "base_action_mode": self._base_action_mode,
            "base_trajectory_points": self._base_trajectory_points,
            "base_trajectory_dt": self._base_trajectory_dt,
            "base_path_coordinate_mode": self._base_path_coordinate_mode,
            "cmd_vel_topic": str(self.config.ros2.cmd_vel_topic),
            "require_live_commands": bool(self.config.ros2.require_live_commands),
            "require_non_arm_commands": bool(self.config.ros2.require_non_arm_commands),
        }

    def _get_canonical_lift_action_key(self) -> str | None:
        if not self._lift_joint_name:
            return None
        return f"{self._lift_joint_name}.{self._lift_action_suffix}"

    @property
    def action_features(self) -> dict[str, type]:
        ft: dict[str, type] = {}

        # Arm positions
        for j in self._arm_joint_names:
            ft[f"{j}.pos"] = float

        # Head positions
        for j in self._head_joint_names:
            ft[f"{j}.pos"] = float

        # Lift command scalar. Canonical key defaults to `<lift_joint>.vel`;
        # set lift_action_suffix="pos" when an old dataset schema is required.
        if self._lift_joint_name:
            ft[self._get_canonical_lift_action_key()] = float

        if self.config.ros2.enable_base:
            if self._schema is not None and self._schema_chassis_action_velocity_enabled():
                if field_enabled(self._schema, ("actions", "chassis", "velocity"), "vx"):
                    ft["chassis.kin_vx"] = float
                if field_enabled(self._schema, ("actions", "chassis", "velocity"), "vy"):
                    ft["chassis.kin_vy"] = float
                if field_enabled(self._schema, ("actions", "chassis", "velocity"), "wz"):
                    ft["chassis.kin_wz"] = float
            elif self._base_action_mode == "twist":
                ft["base_vx"] = float
                ft["base_vy"] = float
                ft["base_wz"] = float
            elif self._base_action_mode == "pose":
                if self._base_path_coordinate_mode == "base_delta":
                    ft["base_target_dx"] = float
                    ft["base_target_dy"] = float
                    ft["base_target_dtheta"] = float
                else:
                    ft["base_target_x"] = float
                    ft["base_target_y"] = float
                    ft["base_target_theta"] = float
            elif self._base_action_mode == "trajectory":
                for i in range(self._base_trajectory_points):
                    if self._base_path_coordinate_mode == "base_delta":
                        ft[f"base_path_{i:02d}_dx"] = float
                        ft[f"base_path_{i:02d}_dy"] = float
                        ft[f"base_path_{i:02d}_dtheta"] = float
                    else:
                        ft[f"base_path_{i:02d}_x"] = float
                        ft[f"base_path_{i:02d}_y"] = float
                        ft[f"base_path_{i:02d}_theta"] = float
            else:
                raise ValueError(
                    "Unsupported base_action_mode="
                    f"{self._base_action_mode!r}; expected twist, pose, or trajectory"
                )

        return ft

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.ros2.is_connected

    def connect(self, calibrate: bool = True) -> None:
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} already connected")

        self.ros2.connect()
        self.configure()

        # Wait for the required teleop command streams to become live before
        # allowing recording to start.
        t0 = time.time()
        connect_timeout_s = float(getattr(self.config.ros2, "connect_timeout_s", 0.0))
        log_interval_s = 5.0
        last_log_time = 0.0
        while True:
            missing = self.ros2.get_missing_required_streams(
                enable_arms=bool(self._arm_joint_names),
                enable_head=bool(self._head_joint_names) and self._require_non_arm_commands,
                enable_lift=bool(self._lift_joint_name) and self._require_non_arm_commands,
                enable_base=self.config.ros2.enable_base,
                require_both_arms=self._require_both_arm_commands,
            )
            if not missing:
                break
            now = time.time()
            elapsed = now - t0
            if now - last_log_time >= log_interval_s:
                missing_str = ", ".join(missing)
                if connect_timeout_s <= 0.0:
                    logger.info(
                        "Waiting for required teleop command stream(s) before recording starts: %s",
                        missing_str,
                    )
                else:
                    logger.info(
                        "Waiting for required teleop command stream(s) before recording starts "
                        "(%.1fs / %.1fs): %s",
                        elapsed,
                        connect_timeout_s,
                        missing_str,
                    )
                last_log_time = now
            if connect_timeout_s > 0.0 and elapsed > connect_timeout_s:
                missing_str = ", ".join(missing)
                raise TimeoutError(
                    "Did not receive required teleop command stream(s) within "
                    f"{connect_timeout_s:.1f}s: "
                    f"{missing_str}. Start the VR teleop nodes and confirm these topics are publishing."
                )
            time.sleep(0.05)

    def calibrate(self) -> None:
        return

    @property
    def is_calibrated(self) -> bool:
        return True

    def configure(self) -> None:
        return

    def get_action(self) -> dict[str, Any]:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        missing = self.ros2.get_missing_required_streams(
            enable_arms=bool(self._arm_joint_names),
            enable_head=bool(self._head_joint_names) and self._require_non_arm_commands,
            enable_lift=bool(self._lift_joint_name) and self._require_non_arm_commands,
            enable_base=self.config.ros2.enable_base,
            require_both_arms=self._require_both_arm_commands,
        )
        if missing:
            missing_str = ", ".join(missing)
            raise ValueError(
                "Required teleop command stream(s) are missing or stale: "
                f"{missing_str}. Refusing to record fallback action labels."
            )

        action: dict[str, float] = {}

        # --- Arms ---
        if self._arm_joint_names:
            latest = self.ros2.get_latest_joint_positions(
                allow_fallback=not self._require_both_arm_commands
            )
            if latest is None:
                raise ValueError(
                    "No arm command data available. Ensure the VR arm teleop node is publishing "
                    f"{self.config.ros2.left_command_topic} or {self.config.ros2.right_command_topic}."
                )

            left, right = latest["left"], latest["right"]
            expected_left = len(self.config.ros2.left_joint_names)
            expected_right = len(self.config.ros2.right_joint_names)
            if len(left) != expected_left or len(right) != expected_right:
                raise ValueError(
                    f"Teleop command length mismatch (left {len(left)}/{expected_left}, "
                    f"right {len(right)}/{expected_right})"
                )

            left_by_name = dict(zip(self.config.ros2.left_joint_names, left))
            right_by_name = dict(zip(self.config.ros2.right_joint_names, right))
            for name in self._act_left_joint_names:
                action[f"{name}.pos"] = float(left_by_name[name])
            for name in self._act_right_joint_names:
                action[f"{name}.pos"] = float(right_by_name[name])

        # --- Head ---
        if self._head_joint_names:
            head = self.ros2.get_latest_head_positions(
                allow_fallback=not self._require_non_arm_commands
            )
            if head is None or len(head) != len(self._head_joint_names):
                raise ValueError(
                    "No live head command data available. Ensure the head teleop node is publishing "
                    f"{self.config.ros2.head_command_topic}."
                )
            for name, value in zip(self._head_joint_names, head):
                action[f"{name}.pos"] = float(value)

        # --- Lift ---
        if self._lift_joint_name:
            lift_command = self.ros2.get_latest_lift_command(
                allow_fallback=not self._require_non_arm_commands
            )
            if lift_command is None:
                raise ValueError(
                    "No live lift command data available. Ensure the lift teleop node is publishing "
                    f"{self.config.ros2.lift_command_topic}."
                )
            action[self._get_canonical_lift_action_key()] = float(lift_command)

        # --- Base ---
        if self.config.ros2.enable_base:
            cmd_vel = self.ros2.get_latest_cmd_vel(
                allow_fallback=not self._require_non_arm_commands
            )
            if cmd_vel is None:
                raise ValueError(
                    "No live base command data available. Ensure the chassis teleop node is publishing "
                    f"{self.config.ros2.cmd_vel_topic}."
                )
            if self._base_action_mode == "twist":
                if self._schema is not None and self._schema_chassis_action_velocity_enabled():
                    if field_enabled(self._schema, ("actions", "chassis", "velocity"), "vx"):
                        action["chassis.kin_vx"] = float(cmd_vel["x.vel"])
                    if field_enabled(self._schema, ("actions", "chassis", "velocity"), "vy"):
                        action["chassis.kin_vy"] = float(cmd_vel["y.vel"])
                    if field_enabled(self._schema, ("actions", "chassis", "velocity"), "wz"):
                        action["chassis.kin_wz"] = float(cmd_vel["theta.vel"])
                else:
                    action["base_vx"] = float(cmd_vel["x.vel"])
                    action["base_vy"] = float(cmd_vel["y.vel"])
                    action["base_wz"] = float(cmd_vel["theta.vel"])
            else:
                target_count = 1 if self._base_action_mode == "pose" else self._base_trajectory_points
                if self._base_path_coordinate_mode == "base_delta":
                    targets = self.ros2.build_base_delta_targets(
                        float(cmd_vel["x.vel"]),
                        float(cmd_vel["y.vel"]),
                        float(cmd_vel["theta.vel"]),
                        points=target_count,
                        dt=self._base_trajectory_dt,
                    )
                else:
                    if self.ros2.get_episode_relative_odom() is None:
                        raise ValueError(
                            f"Base odom pose is not available on {self.config.ros2.odom_topic}; "
                            "cannot record episode-local base pose/path action labels."
                        )
                    targets = self.ros2.build_base_pose_targets(
                        float(cmd_vel["x.vel"]),
                        float(cmd_vel["y.vel"]),
                        float(cmd_vel["theta.vel"]),
                        points=target_count,
                        dt=self._base_trajectory_dt,
                    )
                    if targets is None:
                        raise ValueError(
                            f"Base odom pose is not available on {self.config.ros2.odom_topic}; "
                            "cannot record episode-local base pose/path action labels."
                        )
                if self._base_action_mode == "pose":
                    target = targets[-1]
                    if self._base_path_coordinate_mode == "base_delta":
                        action["base_target_dx"] = float(target["dx"])
                        action["base_target_dy"] = float(target["dy"])
                        action["base_target_dtheta"] = float(target["dtheta"])
                    else:
                        action["base_target_x"] = float(target["x"])
                        action["base_target_y"] = float(target["y"])
                        action["base_target_theta"] = float(target["theta"])
                elif self._base_action_mode == "trajectory":
                    for i, target in enumerate(targets):
                        if self._base_path_coordinate_mode == "base_delta":
                            action[f"base_path_{i:02d}_dx"] = float(target["dx"])
                            action[f"base_path_{i:02d}_dy"] = float(target["dy"])
                            action[f"base_path_{i:02d}_dtheta"] = float(target["dtheta"])
                        else:
                            action[f"base_path_{i:02d}_x"] = float(target["x"])
                            action[f"base_path_{i:02d}_y"] = float(target["y"])
                            action[f"base_path_{i:02d}_theta"] = float(target["theta"])
                else:
                    raise ValueError(
                        "Unsupported base_action_mode="
                        f"{self._base_action_mode!r}; expected twist, pose, or trajectory"
                    )

        return action

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        return

    def disconnect(self) -> None:
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")
        self.ros2.disconnect()

    def begin_episode(self) -> None:
        self.ros2.capture_odom_origin("begin_episode")

    def begin_reset(self) -> None:
        self.ros2.defer_odom_origin_refresh()

    def get_teleop_events(self) -> dict[str, Any]:
        """检测遥操作事件，用于 HIL-SERL 人类干预检测。"""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        left_grip = self.ros2.get_grip_value("left")
        right_grip = self.ros2.get_grip_value("right")

        is_intervention = (left_grip > 0.5) or (right_grip > 0.5)

        return {
            TeleopEvents.IS_INTERVENTION: is_intervention,
            TeleopEvents.TERMINATE_EPISODE: False,
            TeleopEvents.SUCCESS: False,
            TeleopEvents.RERECORD_EPISODE: False,
        }
