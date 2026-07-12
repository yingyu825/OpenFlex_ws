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
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from lerobot.utils.errors import DeviceNotConnectedError

from .config import OpenFlexRos2InterfaceConfig

logger = logging.getLogger(__name__)

try:
    import tf2_ros
except ImportError:  # pragma: no cover - depends on ROS installation
    tf2_ros = None


class OpenFlexRos2Interface:
    """Minimal ROS 2 interface for OpenFlex.

    - subscribes: JointState (usually /joint_states)
    - subscribes: Odometry (usually /odom) — when enable_base is True
    - publishes: Float64MultiArray to left/right forward position controller command topics
    - publishes: Float64MultiArray to head forward position controller command topic
    - publishes: Float64MultiArray to the integrated lift velocity controller topic
    - publishes: Path to /vla/base_path for trajectory tracking
    - publishes: Twist to /cmd_vel only when using the legacy twist action mode

    We keep it minimal/synchronous to match LeRobot's Robot API.
    """

    def __init__(self, config: OpenFlexRos2InterfaceConfig):
        self.config = config

        self._node: Node | None = None
        self._executor: SingleThreadedExecutor | None = None
        self._spin_thread: threading.Thread | None = None

        self._left_pub = None
        self._right_pub = None
        self._head_pub = None
        self._lift_pub = None
        self._cmd_vel_pub = None
        self._base_path_pub = None

        self._joint_state_sub = None
        self._odom_sub = None
        self._fk_odom_sub = None
        self._imu_sub = None
        self._tf_buffer = None
        self._tf_listener = None

        self._lock = threading.Lock()
        self._last_joint_state: JointState | None = None
        self._last_odom: Odometry | None = None
        self._last_fk_odom: Odometry | None = None
        self._last_imu: Imu | None = None
        self.is_connected = False

    def connect(self) -> None:
        if self.is_connected:
            return

        if not rclpy.ok():
            rclpy.init()

        self._node = Node("openflex_lerobot_bridge", namespace=self.config.namespace)

        # --- Arm publishers ---
        self._left_pub = self._node.create_publisher(Float64MultiArray, self.config.left_command_topic, 10)
        self._right_pub = self._node.create_publisher(Float64MultiArray, self.config.right_command_topic, 10)

        # --- Head publisher ---
        if self.config.enable_head:
            self._head_pub = self._node.create_publisher(
                Float64MultiArray, self.config.head_command_topic, 10
            )

        # --- Lift publisher (integrated whole-body lift command topic) ---
        if self.config.enable_lift:
            self._lift_pub = self._node.create_publisher(
                Float64MultiArray, self.config.lift_command_topic, 10
            )

        # --- Base publisher ---
        if self.config.enable_base:
            if self.config.base_action_mode.lower() == "twist":
                self._cmd_vel_pub = self._node.create_publisher(Twist, self.config.cmd_vel_topic, 10)
            else:
                self._base_path_pub = self._node.create_publisher(Path, self.config.base_path_topic, 10)

        # --- Subscribers ---
        self._joint_state_sub = self._node.create_subscription(
            JointState, self.config.joint_states_topic, self._joint_state_cb, 50
        )

        if self.config.enable_base:
            self._odom_sub = self._node.create_subscription(
                Odometry, self.config.odom_topic, self._odom_cb, 50
            )

        if self.config.enable_fk_odom:
            self._fk_odom_sub = self._node.create_subscription(
                Odometry, self.config.fk_odom_topic, self._fk_odom_cb, 50
            )

        if self.config.enable_imu:
            self._imu_sub = self._node.create_subscription(
                Imu, self.config.imu_topic, self._imu_cb, 50
            )

        if self.config.enable_map_pose:
            if tf2_ros is None:
                logger.warning("tf2_ros is not available; map pose observations will be zero")
            else:
                self._tf_buffer = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self._node)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        # Give time to receive at least one joint state.
        time.sleep(0.5)
        self.is_connected = True

    def disconnect(self) -> None:
        if not self.is_connected:
            return

        # Destroy subscriptions
        if self._joint_state_sub is not None:
            self._joint_state_sub.destroy()
            self._joint_state_sub = None
        if self._odom_sub is not None:
            self._odom_sub.destroy()
            self._odom_sub = None
        if self._fk_odom_sub is not None:
            self._fk_odom_sub.destroy()
            self._fk_odom_sub = None
        if self._imu_sub is not None:
            self._imu_sub.destroy()
            self._imu_sub = None
        self._tf_listener = None
        self._tf_buffer = None

        # Destroy publishers
        for pub_attr in ("_left_pub", "_right_pub", "_head_pub", "_lift_pub", "_cmd_vel_pub", "_base_path_pub"):
            pub = getattr(self, pub_attr, None)
            if pub is not None:
                pub.destroy()
                setattr(self, pub_attr, None)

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
            logger.debug("OpenFlexRos2Interface executor shutdown")
        except Exception:
            logger.exception("OpenFlexRos2Interface executor thread crashed")

    # ---- Callbacks ----

    def _joint_state_cb(self, msg: JointState) -> None:
        with self._lock:
            self._last_joint_state = msg

    def _odom_cb(self, msg: Odometry) -> None:
        with self._lock:
            self._last_odom = msg

    def _fk_odom_cb(self, msg: Odometry) -> None:
        with self._lock:
            self._last_fk_odom = msg

    def _imu_cb(self, msg: Imu) -> None:
        with self._lock:
            self._last_imu = msg

    # ---- Getters ----

    @staticmethod
    def _yaw_from_orientation(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _twist_components(msg: Odometry) -> dict[str, float]:
        return {
            "vx": float(msg.twist.twist.linear.x),
            "vy": float(msg.twist.twist.linear.y),
            "wz": float(msg.twist.twist.angular.z),
        }

    def get_joint_states(self, joint_names: list[str]) -> dict[str, dict[str, float]] | None:
        """Return {joint_name: {"pos": ..., "vel": ..., "torque": ...}} for requested joints."""
        with self._lock:
            msg = self._last_joint_state
        if msg is None:
            return None

        name_to_idx = {n: i for i, n in enumerate(msg.name)}
        out: dict[str, dict[str, float]] = {}
        for j in joint_names:
            idx = name_to_idx.get(j)
            if idx is None:
                continue
            pos = float(msg.position[idx]) if idx < len(msg.position) else 0.0
            vel = float(msg.velocity[idx]) if idx < len(msg.velocity) else 0.0
            torque = float(msg.effort[idx]) if idx < len(msg.effort) else 0.0
            out[j] = {"pos": pos, "vel": vel, "torque": torque}
        return out

    def get_joint_positions(self, joint_names: list[str]) -> dict[str, float] | None:
        """Backward-compatible: return {joint_name: position}."""
        states = self.get_joint_states(joint_names)
        if states is None:
            return None
        return {j: s["pos"] for j, s in states.items()}

    def get_base_velocity(self) -> dict[str, float] | None:
        """Return body-frame velocities from /odom twist."""
        with self._lock:
            msg = self._last_odom
        if msg is None:
            return None
        return {
            "x.vel": float(msg.twist.twist.linear.x),
            "y.vel": float(msg.twist.twist.linear.y),
            "theta.vel": float(msg.twist.twist.angular.z),
        }

    def get_odom_pose(self) -> dict[str, float] | None:
        """Return SLAM odom pose: x, y, theta (yaw from quaternion)."""
        with self._lock:
            msg = self._last_odom
        if msg is None:
            return None
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        return {
            "odom_x": float(p.x),
            "odom_y": float(p.y),
            "odom_theta": self._yaw_from_orientation(q),
        }

    def get_fk_velocity(self) -> dict[str, float] | None:
        """Return wheel-kinematics/base-odom twist components."""
        with self._lock:
            msg = self._last_fk_odom
        if msg is None:
            return None
        return self._twist_components(msg)

    def get_imu(self) -> dict[str, float] | None:
        """Return IMU angular velocity and linear acceleration components."""
        with self._lock:
            msg = self._last_imu
        if msg is None:
            return None
        return {
            "angular_vel_x": float(msg.angular_velocity.x),
            "angular_vel_y": float(msg.angular_velocity.y),
            "angular_vel_z": float(msg.angular_velocity.z),
            "linear_acc_x": float(msg.linear_acceleration.x),
            "linear_acc_y": float(msg.linear_acceleration.y),
            "linear_acc_z": float(msg.linear_acceleration.z),
        }

    def get_map_pose(self) -> dict[str, float] | None:
        """Return current base pose in the configured map frame using TF."""
        if self._tf_buffer is None:
            return None
        try:
            transform = self._tf_buffer.lookup_transform(
                self.config.map_frame,
                self.config.base_frame,
                Time(),
            )
        except Exception as exc:
            logger.debug(
                "Map pose TF lookup failed (%s -> %s): %s",
                self.config.map_frame,
                self.config.base_frame,
                exc,
            )
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return {
            "x": float(translation.x),
            "y": float(translation.y),
            "theta": self._yaw_from_orientation(rotation),
        }

    def now_msg(self):
        self._check_connected()
        return self._node.get_clock().now().to_msg()

    # ---- Senders ----

    def _check_connected(self) -> None:
        if not self.is_connected or self._node is None:
            raise DeviceNotConnectedError("OpenFlexRos2Interface not connected")

    def send_left_positions(self, positions: list[float]) -> None:
        self._check_connected()
        msg = Float64MultiArray()
        msg.data = [float(x) for x in positions]
        self._left_pub.publish(msg)

    def send_right_positions(self, positions: list[float]) -> None:
        self._check_connected()
        msg = Float64MultiArray()
        msg.data = [float(x) for x in positions]
        self._right_pub.publish(msg)

    def send_head_positions(self, positions: list[float]) -> None:
        """Send [yaw, pitch] to head forward position controller."""
        self._check_connected()
        if self._head_pub is None:
            raise DeviceNotConnectedError("Head publisher not initialized (enable_head=False?)")
        msg = Float64MultiArray()
        msg.data = [float(x) for x in positions]
        self._head_pub.publish(msg)

    def send_lift_command(self, value: float) -> None:
        """Send the scalar lift command to the integrated velocity controller topic."""
        self._check_connected()
        if self._lift_pub is None:
            raise DeviceNotConnectedError("Lift publisher not initialized (enable_lift=False?)")
        msg = Float64MultiArray()
        msg.data = [float(value)]
        self._lift_pub.publish(msg)

    def send_lift_position(self, position: float) -> None:
        """Backward-compatible alias for the legacy lift action key."""
        self.send_lift_command(position)

    def send_cmd_vel(self, linear_x: float, linear_y: float, angular_z: float) -> None:
        """Send Twist to /cmd_vel."""
        self._check_connected()
        if self._cmd_vel_pub is None:
            raise DeviceNotConnectedError("cmd_vel publisher not initialized (enable_base=False?)")
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.linear.y = float(linear_y)
        msg.angular.z = float(angular_z)
        self._cmd_vel_pub.publish(msg)

    def send_base_path(self, path: Path) -> None:
        """Publish a VLA base path for the trajectory tracking layer."""
        self._check_connected()
        if self._base_path_pub is None:
            raise DeviceNotConnectedError("Base path publisher not initialized")
        self._base_path_pub.publish(path)
