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

try:
    from .config import OpenFlexFollowerRos2Config
    from .robot_bridge import OpenFlexFollowerRos2
    from .ros2_camera import Ros2Camera, Ros2CameraConfig
except ModuleNotFoundError as exc:
    if exc.name != "lerobot":
        raise
    OpenFlexFollowerRos2Config = None
    OpenFlexFollowerRos2 = None
    Ros2Camera = None
    Ros2CameraConfig = None

__all__ = [
    "OpenFlexFollowerRos2Config",
    "OpenFlexFollowerRos2",
    "Ros2Camera",
    "Ros2CameraConfig",
]
