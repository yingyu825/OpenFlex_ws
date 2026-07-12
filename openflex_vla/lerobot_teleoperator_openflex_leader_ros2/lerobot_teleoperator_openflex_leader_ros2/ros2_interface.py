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
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, Float32
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from .config import OpenFlexRos2TeleopInterfaceConfig

logger = logging.getLogger(__name__)


class OpenFlexRos2TeleopInterface:
    """Minimal ROS 2 subscriber interface for the OpenFlex teleoperator feed.

    Subscribes to all command topics published by the VR teleop nodes
    to capture the full-body action during data collection.
    """

    def __init__(self, config: OpenFlexRos2TeleopInterfaceConfig):
        self.config = config

        self._node: Node | None = None
        self._executor: SingleThreadedExecutor | None = None
        self._spin_thread: threading.Thread | None = None

        self._left_sub = None
        self._right_sub = None
        self._joint_state_sub = None
        self._left_grip_sub = None
        self._right_grip_sub = None
        self._head_sub = None
        self._lift_sub = None
        self._cmd_vel_sub = None
        self._odom_sub = None

        self._lock = threading.Lock()
        self._last_left: list[float] | None = None
        self._last_right: list[float] | None = None
        self._joint_states: dict[str, float] = {}
        self._left_grip_value: float = 0.0
        self._right_grip_value: float = 0.0
        self._warned_left_len = False
        self._warned_right_len = False

        # Whole-body state
        self._last_head: list[float] | None = None  # [yaw, pitch]
        self._last_lift_command: float | None = None
        self._last_cmd_vel: Twist | None = None
        self._last_odom: Odometry | None = None
        self._last_left_time: float | None = None
        self._last_right_time: float | None = None
        self._last_head_time: float | None = None
        self._last_lift_time: float | None = None
        self._last_cmd_vel_time: float | None = None
        self._last_odom_time: float | None = None
        self._odom_origin: dict[str, float] | None = None
        self._pending_odom_origin_reason: str | None = "connect"

        self.is_connected = False

    def connect(self) -> None:
        if self.is_connected:
            return

        if not rclpy.ok():
            rclpy.init()

        self._node = Node("openflex_lerobot_teleop_bridge", namespace=self.config.namespace)
        command_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

        # --- Arm command subscribers ---
        self._left_sub = self._node.create_subscription(
            Float64MultiArray, self.config.left_command_topic, self._left_cb, command_qos
        )
        self._right_sub = self._node.create_subscription(
            Float64MultiArray, self.config.right_command_topic, self._right_cb, command_qos
        )

        # --- Joint states fallback ---
        self._joint_state_sub = self._node.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 5
        )

        # --- VR grip for intervention detection ---
        self._left_grip_sub = self._node.create_subscription(
            Float32, "/pico_left_controller/grip", self._left_grip_cb, 5
        )
        self._right_grip_sub = self._node.create_subscription(
            Float32, "/pico_right_controller/grip", self._right_grip_cb, 5
        )

        # --- Head command subscriber ---
        if self.config.enable_head:
            self._head_sub = self._node.create_subscription(
                Float64MultiArray, self.config.head_command_topic, self._head_cb, command_qos
            )

        # --- Lift command subscriber (integrated velocity controller topic) ---
        if self.config.enable_lift:
            self._lift_sub = self._node.create_subscription(
                Float64MultiArray, self.config.lift_command_topic, self._lift_cb, command_qos
            )

        # --- Base cmd_vel subscriber ---
        if self.config.enable_base:
            self._cmd_vel_sub = self._node.create_subscription(
                Twist, self.config.cmd_vel_topic, self._cmd_vel_cb, command_qos
            )
            if self.config.base_action_mode.lower() != "twist":
                self._odom_sub = self._node.create_subscription(
                    Odometry, self.config.odom_topic, self._odom_cb, 50
                )

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        time.sleep(0.2)
        self.is_connected = True

    def disconnect(self) -> None:
        if not self.is_connected:
            return

        for attr in ("_left_sub", "_right_sub", "_joint_state_sub",
                      "_left_grip_sub", "_right_grip_sub",
                      "_head_sub", "_lift_sub", "_cmd_vel_sub", "_odom_sub"):
            sub = getattr(self, attr, None)
            if sub is not None:
                sub.destroy()
                setattr(self, attr, None)

        if self._node is not None:
            self._node.destroy_node()
            self._node = None

        if self._executor is not None:
            self._executor.shutdown()
            self._executor = None

        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)
            self._spin_thread = None

        self.is_connected = False

    def _spin(self) -> None:
        try:
            if self._executor is not None:
                self._executor.spin()
        except ExternalShutdownException:
            logger.debug("OpenFlexRos2TeleopInterface executor shutdown")
        except Exception:
            logger.exception("OpenFlexRos2TeleopInterface executor thread crashed")

    # ---- Callbacks ----

    def _left_cb(self, msg: Float64MultiArray) -> None:
        data = [float(x) for x in msg.data]
        expected = len(self.config.left_joint_names)
        if expected and len(data) != expected:
            if not self._warned_left_len:
                logger.warning(
                    "Left command length %s does not match expected joint count %s; ignoring message",
                    len(data), expected,
                )
                self._warned_left_len = True
            return
        with self._lock:
            self._last_left = data
            self._last_left_time = time.monotonic()

    def _right_cb(self, msg: Float64MultiArray) -> None:
        data = [float(x) for x in msg.data]
        expected = len(self.config.right_joint_names)
        if expected and len(data) != expected:
            if not self._warned_right_len:
                logger.warning(
                    "Right command length %s does not match expected joint count %s; ignoring message",
                    len(data), expected,
                )
                self._warned_right_len = True
            return
        with self._lock:
            self._last_right = data
            self._last_right_time = time.monotonic()

    def _joint_state_cb(self, msg: JointState) -> None:
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joint_states[name] = float(pos)

    def _left_grip_cb(self, msg: Float32) -> None:
        with self._lock:
            self._left_grip_value = float(msg.data)

    def _right_grip_cb(self, msg: Float32) -> None:
        with self._lock:
            self._right_grip_value = float(msg.data)

    def _head_cb(self, msg: Float64MultiArray) -> None:
        with self._lock:
            self._last_head = [float(x) for x in msg.data]
            self._last_head_time = time.monotonic()

    def _lift_cb(self, msg: Float64MultiArray) -> None:
        with self._lock:
            if msg.data:
                self._last_lift_command = float(msg.data[0])
                self._last_lift_time = time.monotonic()

    def _cmd_vel_cb(self, msg: Twist) -> None:
        with self._lock:
            self._last_cmd_vel = msg
            self._last_cmd_vel_time = time.monotonic()

    def _odom_cb(self, msg: Odometry) -> None:
        with self._lock:
            self._last_odom = msg
            self._last_odom_time = time.monotonic()

    # ---- Getters ----

    def _is_live(self, timestamp: float | None) -> bool:
        if timestamp is None:
            return False
        timeout_s = float(self.config.command_timeout_s)
        if timeout_s <= 0.0:
            return True
        return (time.monotonic() - timestamp) <= timeout_s

    @staticmethod
    def _has_received(timestamp: float | None) -> bool:
        return timestamp is not None

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _yaw_from_odom(msg: Odometry) -> float:
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _get_odom_pose_locked(self) -> dict[str, float] | None:
        msg = self._last_odom
        if msg is None:
            return None
        p = msg.pose.pose.position
        return {
            "odom_x": float(p.x),
            "odom_y": float(p.y),
            "odom_theta": self._yaw_from_odom(msg),
        }

    def _capture_odom_origin_locked(self, reason: str) -> bool:
        odom_pose = self._get_odom_pose_locked()
        if odom_pose is None:
            self._pending_odom_origin_reason = reason
            logger.warning("Cannot capture teleop odom origin for %s: odom not available yet", reason)
            return False
        self._odom_origin = dict(odom_pose)
        self._pending_odom_origin_reason = None
        logger.info(
            "Captured teleop odom origin for %s at x=%.3f y=%.3f theta=%.3f",
            reason,
            self._odom_origin["odom_x"],
            self._odom_origin["odom_y"],
            self._odom_origin["odom_theta"],
        )
        return True

    def capture_odom_origin(self, reason: str) -> bool:
        with self._lock:
            return self._capture_odom_origin_locked(reason)

    def defer_odom_origin_refresh(self) -> None:
        with self._lock:
            self._odom_origin = None
            self._pending_odom_origin_reason = "reset"

    def get_episode_relative_odom(self) -> dict[str, float] | None:
        with self._lock:
            odom_pose = self._get_odom_pose_locked()
            if odom_pose is None:
                return None
            if self._pending_odom_origin_reason is not None:
                self._capture_odom_origin_locked(self._pending_odom_origin_reason)
            if self._odom_origin is None:
                self._capture_odom_origin_locked("lazy")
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

    def build_base_pose_targets(
        self,
        vx: float,
        vy: float,
        wz: float,
        *,
        points: int,
        dt: float,
    ) -> list[dict[str, float]] | None:
        pose = self.get_episode_relative_odom()
        if pose is None:
            return None

        x = pose["odom_x"]
        y = pose["odom_y"]
        theta = pose["odom_theta"]
        targets: list[dict[str, float]] = []
        for _ in range(max(1, int(points))):
            x += (float(vx) * math.cos(theta) - float(vy) * math.sin(theta)) * float(dt)
            y += (float(vx) * math.sin(theta) + float(vy) * math.cos(theta)) * float(dt)
            theta = self._normalize_angle(theta + float(wz) * float(dt))
            targets.append({"x": x, "y": y, "theta": theta})
        return targets

    def build_base_delta_targets(
        self,
        vx: float,
        vy: float,
        wz: float,
        *,
        points: int,
        dt: float,
    ) -> list[dict[str, float]]:
        x = 0.0
        y = 0.0
        theta = 0.0
        targets: list[dict[str, float]] = []
        for _ in range(max(1, int(points))):
            x += (float(vx) * math.cos(theta) - float(vy) * math.sin(theta)) * float(dt)
            y += (float(vx) * math.sin(theta) + float(vy) * math.cos(theta)) * float(dt)
            theta = self._normalize_angle(theta + float(wz) * float(dt))
            targets.append({"dx": x, "dy": y, "dtheta": theta})
        return targets

    def get_missing_required_streams(
        self,
        *,
        enable_arms: bool = True,
        enable_head: bool,
        enable_lift: bool,
        enable_base: bool,
        require_both_arms: bool = False,
    ) -> list[str]:
        if not self.config.require_live_commands:
            return []

        with self._lock:
            left_time = self._last_left_time
            right_time = self._last_right_time
            head_time = self._last_head_time
            lift_time = self._last_lift_time
            cmd_vel_time = self._last_cmd_vel_time
            odom_time = self._last_odom_time

        missing: list[str] = []
        if enable_arms:
            left_received = self._is_live(left_time)
            right_received = self._is_live(right_time)
            if require_both_arms:
                if not left_received:
                    missing.append(self.config.left_command_topic)
                if not right_received:
                    missing.append(self.config.right_command_topic)
            elif not (left_received or right_received):
                missing.extend([self.config.left_command_topic, self.config.right_command_topic])
        if enable_head and not self._is_live(head_time):
            missing.append(self.config.head_command_topic)
        if enable_lift and not self._is_live(lift_time):
            missing.append(self.config.lift_command_topic)
        if enable_base and not self._is_live(cmd_vel_time):
            missing.append(self.config.cmd_vel_topic)
        if (
            enable_base
            and self.config.base_action_mode.lower() != "twist"
            and not self._is_live(odom_time)
        ):
            missing.append(self.config.odom_topic)
        return missing

    def get_grip_value(self, side: str) -> float:
        with self._lock:
            if side == "left":
                return self._left_grip_value
            elif side == "right":
                return self._right_grip_value
            else:
                raise ValueError(f"Unknown side: {side}")

    def _get_fallback_from_joint_states(self, joint_names: list[str]) -> list[float] | None:
        with self._lock:
            if not self._joint_states:
                return None
            result = []
            for name in joint_names:
                if name in self._joint_states:
                    result.append(self._joint_states[name])
                else:
                    return None
            return result

    def get_latest_joint_positions(
        self, *, allow_fallback: bool = False
    ) -> dict[str, list[float]] | None:
        """Return the most recent left/right command vectors."""
        with self._lock:
            left = list(self._last_left) if self._last_left is not None else None
            right = list(self._last_right) if self._last_right is not None else None
            left_time = self._last_left_time
            right_time = self._last_right_time

        left_live = self._is_live(left_time)
        right_live = self._is_live(right_time)

        if left is not None and right is not None and left_live and right_live:
            return {"left": left, "right": right}

        if self.config.require_live_commands and not allow_fallback:
            return None

        if left is None or not left_live:
            left = self._get_fallback_from_joint_states(self.config.left_joint_names)
            if left is not None:
                logger.debug("Left commands missing or stale, using current joint_states")
        if right is None or not right_live:
            right = self._get_fallback_from_joint_states(self.config.right_joint_names)
            if right is not None:
                logger.debug("Right commands missing or stale, using current joint_states")

        if left is None or right is None:
            return None

        return {"left": left, "right": right}

    def get_latest_head_positions(self, *, allow_fallback: bool = False) -> list[float] | None:
        """Return latest [yaw, pitch] from head command topic."""
        with self._lock:
            if self._last_head is not None and self._is_live(self._last_head_time):
                return list(self._last_head)
        if self.config.require_live_commands and not allow_fallback:
            return None
        # Fallback to joint_states
        return self._get_fallback_from_joint_states(self.config.head_joint_names)

    def get_latest_lift_command(self, *, allow_fallback: bool = False) -> float | None:
        """Return latest lift scalar command from /velocity_controller/commands."""
        with self._lock:
            if self._is_live(self._last_lift_time):
                return self._last_lift_command
        if self.config.require_live_commands and not allow_fallback:
            return None
        return 0.0

    def get_latest_lift_position(self) -> float | None:
        """Backward-compatible alias for the legacy lift action key."""
        return self.get_latest_lift_command()

    def get_latest_cmd_vel(self, *, allow_fallback: bool = False) -> dict[str, float] | None:
        """Return latest body-frame velocity command from /cmd_vel."""
        with self._lock:
            if self._is_live(self._last_cmd_vel_time) and self._last_cmd_vel is not None:
                return {
                    "x.vel": float(self._last_cmd_vel.linear.x),
                    "y.vel": float(self._last_cmd_vel.linear.y),
                    "theta.vel": float(self._last_cmd_vel.angular.z),
                }
        if self.config.require_live_commands and not allow_fallback:
            return None
        return {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
