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

from setuptools import setup, find_packages

package_name = "lerobot_teleoperator_openflex_leader_ros2"

setup(
    name=package_name,
    version="0.0.1",
    author="OpenFlex Team",
    description="LeRobot teleoperator plugin for OpenFlex that consumes ROS 2 VR topics.",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    python_requires=">=3.10",
    install_requires=[
        "lerobot",
        "lerobot_robot_openflex_follower_ros2",
        "rclpy",
    ],
)
