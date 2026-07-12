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

"""ROS2 图像话题相机实现。

通过订阅 ROS2 图像话题获取相机数据，支持跨设备网络传输。
相机硬件连接在工控机上，通过 ROS2 DDS 将图像数据发送到其他设备。
"""

from __future__ import annotations

import abc
import logging
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CompressedImage

from lerobot.cameras.camera import Camera
from lerobot.cameras.configs import CameraConfig, ColorMode, Cv2Rotation
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

logger = logging.getLogger(__name__)


def get_cv2_rotation(rotation: Cv2Rotation) -> int | None:
    """Convert Cv2Rotation enum to OpenCV rotation constant."""
    if rotation == Cv2Rotation.NO_ROTATION:
        return None
    elif rotation == Cv2Rotation.ROTATE_90:
        return cv2.ROTATE_90_CLOCKWISE
    elif rotation == Cv2Rotation.ROTATE_180:
        return cv2.ROTATE_180
    elif rotation == Cv2Rotation.ROTATE_270:
        return cv2.ROTATE_90_COUNTERCLOCKWISE
    return None


@CameraConfig.register_subclass("ros2")
@dataclass(kw_only=True)
class Ros2CameraConfig(CameraConfig):
    """ROS2 图像话题相机配置。

    通过订阅 ROS2 图像话题获取相机数据，支持跨设备网络传输。

    Attributes:
        image_topic: 要订阅的图像话题名称
        use_compressed: 是否使用压缩图像话题 (CompressedImage)
        jpeg_quality: JPEG 压缩质量 (1-100)，仅在 use_compressed=True 时有效
        color_mode: 输出颜色模式 (RGB 或 BGR)
        rotation: 图像旋转角度
        use_depth: 是否同时订阅深度图
        depth_topic: 深度图话题名称 (如果 use_depth=True)
        depth_use_compressed: 是否使用 compressedDepth 深度图话题
        qos_reliability: QoS 可靠性策略 ("best_effort" 或 "reliable")
        queue_size: 订阅队列深度
    """

    image_topic: str = "/camera/color/image_raw"
    use_compressed: bool = True  # 默认使用压缩话题，节省带宽
    jpeg_quality: int = 90  # JPEG 压缩质量 (1-100)
    color_mode: ColorMode = ColorMode.RGB
    rotation: Cv2Rotation = Cv2Rotation.NO_ROTATION
    use_depth: bool = False
    depth_topic: str = "/camera/depth/image_raw"
    depth_use_compressed: bool = False
    depth_near_mm: float = 0.0
    depth_far_mm: float = 3000.0
    depth_visualization_channels: int = 3
    qos_reliability: str = "best_effort"  # "best_effort" 延迟低，"reliable" 保证送达
    queue_size: int = 1  # 只保留最新帧，减少延迟


class Ros2Camera(Camera):
    """通过 ROS2 话题订阅获取图像的相机类。

    工作原理:
    1. 相机硬件连接在工控机上，工控机运行 RealSense ROS2 节点发布图像
    2. 本类创建 ROS2 订阅者，接收图像话题（支持原始和压缩格式）
    3. 通过 ROS2 DDS，图像可以跨设备网络传输

    优点:
    - 相机只需连接一台设备，其他设备通过网络获取图像
    - 无需在多设备间插拔相机线
    - 解决多 USB 相机带宽不足问题
    - 支持压缩图像传输，大幅降低网络带宽占用

    Example:
        # 使用压缩图像（推荐）
        config = Ros2CameraConfig(
            image_topic="/cam_left/color/image/compressed",
            use_compressed=True,
            jpeg_quality=90,
            fps=15,
            width=424,
            height=240,
        )
        camera = Ros2Camera(config)
        camera.connect()
        frame = camera.async_read()
        camera.disconnect()
    """

    def __init__(self, config: Ros2CameraConfig):
        super().__init__(config)
        self.config = config

        self._node: Node | None = None
        self._executor: SingleThreadedExecutor | None = None
        self._spin_thread: threading.Thread | None = None

        self._image_sub = None
        self._depth_sub = None

        self._lock = threading.Lock()
        self._latest_frame: NDArray[Any] | None = None
        self._latest_depth: NDArray[Any] | None = None
        self._latest_frame_time_s: float | None = None
        self._latest_depth_time_s: float | None = None
        self._frame_seq = 0
        self._depth_seq = 0
        self._last_async_read_info: dict[str, Any] = {}
        self._last_depth_read_info: dict[str, Any] = {}
        self._new_frame_event = threading.Event()
        self._new_depth_event = threading.Event()

        self._is_connected = False
        self.rotation: int | None = get_cv2_rotation(config.rotation)

    def __str__(self) -> str:
        return f"Ros2Camera({self.config.image_topic})"

    @property
    def is_connected(self) -> bool:
        """检查相机是否已连接。"""
        return self._is_connected

    @staticmethod
    def find_cameras() -> list[dict[str, Any]]:
        """查找可用的 ROS2 图像话题。

        注意: 需要 ROS2 环境已初始化。
        """
        found = []

        if not rclpy.ok():
            try:
                rclpy.init()
            except Exception:
                return found

        try:
            node = Node("ros2_camera_finder")
            topic_names_and_types = node.get_topic_names_and_types()

            for topic_name, topic_types in topic_names_and_types:
                if "sensor_msgs/msg/Image" in topic_types:
                    found.append({
                        "type": "Ros2Camera",
                        "topic": topic_name,
                        "id": topic_name,
                        "compressed": False,
                    })
                elif "sensor_msgs/msg/CompressedImage" in topic_types:
                    found.append({
                        "type": "Ros2Camera",
                        "topic": topic_name,
                        "id": topic_name,
                        "compressed": True,
                    })

            node.destroy_node()
        except Exception as e:
            logger.warning(f"Failed to find ROS2 cameras: {e}")

        return found

    def connect(self, warmup: bool = True) -> None:
        """连接到 ROS2 图像话题。

        Args:
            warmup: 是否等待接收第一帧图像
        """
        if self.is_connected:
            raise DeviceAlreadyConnectedError(f"{self} is already connected.")

        # 初始化 ROS2
        if not rclpy.ok():
            rclpy.init()

        # 创建节点
        node_name = f"ros2_camera_{self.config.image_topic.replace('/', '_').strip('_')}"
        self._node = Node(node_name)

        # 配置 QoS
        if self.config.qos_reliability == "reliable":
            reliability = ReliabilityPolicy.RELIABLE
        else:
            reliability = ReliabilityPolicy.BEST_EFFORT

        qos_profile = QoSProfile(
            reliability=reliability,
            history=HistoryPolicy.KEEP_LAST,
            depth=self.config.queue_size,
        )

        # 创建图像订阅者（根据配置选择原始或压缩格式）
        if self.config.use_compressed:
            self._image_sub = self._node.create_subscription(
                CompressedImage,
                self.config.image_topic,
                self._compressed_image_callback,
                qos_profile,
            )
            logger.info(f"{self} subscribing to compressed image topic: {self.config.image_topic}")
        else:
            self._image_sub = self._node.create_subscription(
                Image,
                self.config.image_topic,
                self._image_callback,
                qos_profile,
            )
            logger.info(f"{self} subscribing to raw image topic: {self.config.image_topic}")

        # 如果需要深度图，创建深度订阅者
        if self.config.use_depth:
            if self.config.depth_use_compressed:
                self._depth_sub = self._node.create_subscription(
                    CompressedImage,
                    self.config.depth_topic,
                    self._compressed_depth_callback,
                    qos_profile,
                )
                logger.info(f"{self} subscribing to compressed depth topic: {self.config.depth_topic}")
            else:
                self._depth_sub = self._node.create_subscription(
                    Image,
                    self.config.depth_topic,
                    self._depth_callback,
                    qos_profile,
                )
                logger.info(f"{self} subscribing to raw depth topic: {self.config.depth_topic}")

        # 启动 executor 线程
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin, daemon=True)
        self._spin_thread.start()

        self._is_connected = True

        # 等待第一帧
        if warmup:
            logger.info(f"{self} waiting for first frame...")
            t0 = time.time()
            timeout = 10.0  # 网络传输可能需要更长时间
            while self._latest_frame is None:
                if time.time() - t0 > timeout:
                    logger.warning(f"{self} timeout waiting for first frame. "
                                   f"Ensure the image publisher is running.")
                    break
                time.sleep(0.1)

            if self._latest_frame is not None:
                logger.info(f"{self} connected, receiving frames.")

    def disconnect(self) -> None:
        """断开与 ROS2 话题的连接。"""
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        # 销毁订阅者
        if self._image_sub is not None:
            self._node.destroy_subscription(self._image_sub)
            self._image_sub = None

        if self._depth_sub is not None:
            self._node.destroy_subscription(self._depth_sub)
            self._depth_sub = None

        # 停止 executor
        if self._executor is not None:
            self._executor.shutdown()
            self._executor = None

        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)
            self._spin_thread = None

        # 销毁节点
        if self._node is not None:
            self._node.destroy_node()
            self._node = None

        self._is_connected = False
        self._latest_frame = None
        self._latest_depth = None

        logger.info(f"{self} disconnected.")

    def _spin(self) -> None:
        try:
            if self._executor is not None:
                self._executor.spin()
        except ExternalShutdownException:
            logger.debug("%s executor shutdown", self)
        except Exception:
            logger.exception("%s executor thread crashed", self)

    def _image_callback(self, msg: Image) -> None:
        """处理接收到的原始图像消息。"""
        try:
            # 将 ROS2 Image 消息转换为 numpy 数组
            frame = self._ros_image_to_numpy(msg)

            # 应用后处理（颜色转换、旋转）
            frame = self._postprocess_image(frame)

            with self._lock:
                self._latest_frame = frame
                self._latest_frame_time_s = time.perf_counter()
                self._frame_seq += 1
            self._new_frame_event.set()

        except Exception as e:
            logger.error(f"Error processing image from {self.config.image_topic}: {e}")

    def _compressed_image_callback(self, msg: CompressedImage) -> None:
        """处理接收到的压缩图像消息。"""
        try:
            # 将压缩图像解码为 numpy 数组
            np_arr = np.frombuffer(msg.data, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

            if frame is None:
                logger.error(f"Failed to decode compressed image from {self.config.image_topic}")
                return

            # cv2.imdecode 返回 BGR 格式
            # 根据配置的 color_mode 进行转换
            if self.config.color_mode == ColorMode.RGB:
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            # 否则保持 BGR

            # 应用后处理（旋转、resize）
            frame = self._postprocess_image(frame)

            with self._lock:
                self._latest_frame = frame
                self._latest_frame_time_s = time.perf_counter()
                self._frame_seq += 1
            self._new_frame_event.set()

        except Exception as e:
            logger.error(f"Error processing compressed image from {self.config.image_topic}: {e}")

    def _depth_callback(self, msg: Image) -> None:
        """处理接收到的深度图消息。"""
        try:
            # 深度图通常是 16UC1 格式
            if msg.encoding == "16UC1" or msg.encoding == "mono16":
                depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float32)
            elif msg.encoding == "32FC1":
                depth = (
                    np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width) * 1000.0
                )
            else:
                logger.warning(f"Unsupported depth encoding: {msg.encoding}")
                return

            # 应用旋转
            if self.rotation is not None:
                depth = cv2.rotate(depth, self.rotation)

            with self._lock:
                self._latest_depth = depth
                self._latest_depth_time_s = time.perf_counter()
                self._depth_seq += 1
            self._new_depth_event.set()

        except Exception as e:
            logger.error(f"Error processing depth from {self.config.depth_topic}: {e}")

    def _compressed_depth_callback(self, msg: CompressedImage) -> None:
        """处理 compressedDepth 深度图消息。"""
        try:
            depth = self._compressed_depth_to_numpy(msg)

            if self.rotation is not None:
                depth = cv2.rotate(depth, self.rotation)

            with self._lock:
                self._latest_depth = depth
                self._latest_depth_time_s = time.perf_counter()
                self._depth_seq += 1
            self._new_depth_event.set()

        except Exception as e:
            logger.error(f"Error processing compressed depth from {self.config.depth_topic}: {e}")

    def _ros_image_to_numpy(self, msg: Image) -> NDArray[Any]:
        """将 ROS2 Image 消息转换为 numpy 数组。"""
        # 根据编码确定数据类型和通道数
        encoding = msg.encoding.lower()

        if encoding in ("rgb8", "bgr8"):
            dtype = np.uint8
            channels = 3
        elif encoding in ("rgba8", "bgra8"):
            dtype = np.uint8
            channels = 4
        elif encoding == "mono8":
            dtype = np.uint8
            channels = 1
        elif encoding == "mono16" or encoding == "16uc1":
            dtype = np.uint16
            channels = 1
        else:
            # 默认尝试作为 RGB8
            dtype = np.uint8
            channels = 3
            logger.warning(f"Unknown encoding '{msg.encoding}', assuming RGB8")

        # 转换为 numpy 数组
        if channels == 1:
            frame = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width)
        else:
            frame = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width, channels)

        # 处理 RGBA -> RGB
        if channels == 4:
            frame = frame[:, :, :3]

        # 处理 BGR -> RGB 或 RGB -> BGR
        if encoding == "bgr8" or encoding == "bgra8":
            # 输入是 BGR
            if self.config.color_mode == ColorMode.RGB:
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            # 否则保持 BGR
        else:
            # 输入是 RGB
            if self.config.color_mode == ColorMode.BGR:
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            # 否则保持 RGB

        return frame

    def _compressed_depth_to_numpy(self, msg: CompressedImage) -> NDArray[Any]:
        """将 image_transport compressedDepth 消息解码成毫米单位深度图。"""
        data = bytes(msg.data)
        fmt = (msg.format or "").upper()

        # compressed_depth_image_transport prepends a 12-byte ConfigHeader
        # before the PNG payload. Some custom publishers may send plain PNG,
        # so fall back to the full payload if the header-stripped decode fails.
        payload = data[12:] if "COMPRESSEDDEPTH" in fmt and len(data) > 12 else data
        depth = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_UNCHANGED)
        if depth is None and payload is not data:
            depth = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
        if depth is None:
            raise ValueError(f"Failed to decode compressed depth image: format={msg.format!r}")

        if depth.ndim == 3:
            depth = depth[:, :, 0]

        if "32FC1" in fmt:
            depth = depth.astype(np.float32)
            if "COMPRESSEDDEPTH" in fmt and len(data) >= 12:
                _, depth_quant_a, depth_quant_b = struct.unpack("iff", data[:12])
                valid_mask = depth > 0
                decoded = np.zeros(depth.shape, dtype=np.float32)
                decoded[valid_mask] = depth_quant_a / (depth[valid_mask] - depth_quant_b)
                depth = decoded
            # ROS 32FC1 depth is conventionally meters; internal code uses mm.
            depth = depth * 1000.0
        elif depth.dtype == np.uint16:
            depth = depth.astype(np.float32)
        else:
            depth = depth.astype(np.float32)

        return depth

    def _depth_to_visualization(self, depth_mm: NDArray[Any]) -> NDArray[Any]:
        near_mm = float(max(self.config.depth_near_mm, 0.0))
        far_mm = float(max(self.config.depth_far_mm, near_mm + 1.0))
        depth_vis = np.zeros(depth_mm.shape, dtype=np.uint8)

        valid_mask = np.isfinite(depth_mm) & (depth_mm > 0.0)
        if np.any(valid_mask):
            clipped = np.clip(depth_mm[valid_mask], near_mm, far_mm)
            normalized = (clipped - near_mm) / (far_mm - near_mm)
            depth_vis[valid_mask] = np.round(normalized * 255.0).astype(np.uint8)

        if self.config.depth_visualization_channels == 1:
            return depth_vis[..., None]

        return np.repeat(depth_vis[..., None], self.config.depth_visualization_channels, axis=2)

    def _postprocess_image(self, frame: NDArray[Any]) -> NDArray[Any]:
        """应用后处理：旋转等。"""
        if self.rotation is not None:
            frame = cv2.rotate(frame, self.rotation)
        target_size = (int(self.config.width), int(self.config.height))
        current_size = (int(frame.shape[1]), int(frame.shape[0]))
        if all(v > 0 for v in target_size) and current_size != target_size:
            frame = cv2.resize(frame, target_size, interpolation=cv2.INTER_AREA)
        return frame

    def read(self, color_mode: ColorMode | None = None) -> NDArray[Any]:
        """同步读取一帧图像。

        注意: 对于 ROS2 相机，这个方法返回最近接收到的帧。
        如果没有新帧，会等待直到超时。
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        # 等待新帧
        self._new_frame_event.wait(timeout=1.0)

        with self._lock:
            if self._latest_frame is None:
                raise RuntimeError(f"No frame available from {self}")
            frame = self._latest_frame.copy()

        # 如果请求不同的颜色模式，进行转换
        if color_mode is not None and color_mode != self.config.color_mode:
            if color_mode == ColorMode.BGR and self.config.color_mode == ColorMode.RGB:
                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            elif color_mode == ColorMode.RGB and self.config.color_mode == ColorMode.BGR:
                frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        return frame

    def async_read(self, timeout_ms: float = 200) -> NDArray[Any]:
        """异步读取最新的一帧图像。

        Args:
            timeout_ms: 等待新帧的超时时间（毫秒）

        Returns:
            最新的图像帧 (numpy 数组)
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        # 等待新帧或超时
        start_s = time.perf_counter()
        got_frame = self._new_frame_event.wait(timeout=timeout_ms / 1000.0)
        end_s = time.perf_counter()

        with self._lock:
            info = {
                "timeout_ms": float(timeout_ms),
                "wait_ms": (end_s - start_s) * 1000.0,
                "got_event": bool(got_frame),
                **self._frame_status_locked(end_s),
            }
            if self._latest_frame is None:
                self._last_async_read_info = info
                raise TimeoutError(f"No frame received from {self} within {timeout_ms}ms. "
                                   f"Ensure the image publisher is running and topic is correct.")
            frame = self._latest_frame.copy()
            self._new_frame_event.clear()
            self._last_async_read_info = info

        return frame

    def _frame_status_locked(self, now_s: float) -> dict[str, Any]:
        frame_age_ms = None
        if self._latest_frame_time_s is not None:
            frame_age_ms = max(0.0, (now_s - self._latest_frame_time_s) * 1000.0)
        return {
            "has_frame": self._latest_frame is not None,
            "frame_seq": self._frame_seq,
            "frame_age_ms": frame_age_ms,
        }

    def get_frame_status(self) -> dict[str, Any]:
        now_s = time.perf_counter()
        with self._lock:
            return dict(self._frame_status_locked(now_s))

    def get_last_async_read_info(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._last_async_read_info)

    def has_received_frame(self) -> bool:
        with self._lock:
            return self._latest_frame is not None

    def get_cached_frame(self) -> NDArray[Any] | None:
        with self._lock:
            if self._latest_frame is None:
                return None
            return self._latest_frame.copy()

    def read_depth(self, timeout_ms: float = 200) -> NDArray[Any]:
        """读取深度图。

        Args:
            timeout_ms: 超时时间（毫秒）

        Returns:
            深度图 (numpy 数组)
        """
        if not self.is_connected:
            raise DeviceNotConnectedError(f"{self} is not connected.")

        if not self.config.use_depth:
            raise RuntimeError(f"Depth is not enabled for {self}")

        start_s = time.perf_counter()
        self._new_depth_event.wait(timeout=timeout_ms / 1000.0)
        end_s = time.perf_counter()

        with self._lock:
            info = {
                "timeout_ms": float(timeout_ms),
                "wait_ms": (end_s - start_s) * 1000.0,
                **self._depth_status_locked(end_s),
            }
            if self._latest_depth is None:
                self._last_depth_read_info = info
                raise TimeoutError(f"No depth frame received from {self}")
            depth = self._latest_depth.copy()
            self._new_depth_event.clear()
            self._last_depth_read_info = info

        target_size = (int(self.config.width), int(self.config.height))
        current_size = (int(depth.shape[1]), int(depth.shape[0]))
        if all(v > 0 for v in target_size) and current_size != target_size:
            depth = cv2.resize(depth, target_size, interpolation=cv2.INTER_NEAREST)
        return depth

    def _depth_status_locked(self, now_s: float) -> dict[str, Any]:
        depth_age_ms = None
        if self._latest_depth_time_s is not None:
            depth_age_ms = max(0.0, (now_s - self._latest_depth_time_s) * 1000.0)
        return {
            "has_depth": self._latest_depth is not None,
            "depth_seq": self._depth_seq,
            "depth_age_ms": depth_age_ms,
        }

    def get_depth_status(self) -> dict[str, Any]:
        now_s = time.perf_counter()
        with self._lock:
            return dict(self._depth_status_locked(now_s))

    def get_last_depth_read_info(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._last_depth_read_info)

    def read_depth_visualization(self, timeout_ms: float = 200) -> NDArray[Any]:
        """读取可直接送入 LeRobot 视觉栈的 uint8 深度图。"""
        depth = self.read_depth(timeout_ms=timeout_ms)
        return self._depth_to_visualization(depth)

    def has_received_depth(self) -> bool:
        with self._lock:
            return self._latest_depth is not None

    def get_cached_depth_visualization(self) -> NDArray[Any] | None:
        with self._lock:
            if self._latest_depth is None:
                return None
            depth = self._latest_depth.copy()
        target_size = (int(self.config.width), int(self.config.height))
        current_size = (int(depth.shape[1]), int(depth.shape[0]))
        if all(v > 0 for v in target_size) and current_size != target_size:
            depth = cv2.resize(depth, target_size, interpolation=cv2.INTER_NEAREST)
        return self._depth_to_visualization(depth)
