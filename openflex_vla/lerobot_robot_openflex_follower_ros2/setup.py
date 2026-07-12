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

import os
import sys
from pathlib import Path

import setuptools

while "--editable" in sys.argv:
    sys.argv.remove("--editable")
while "--uninstall" in sys.argv:
    sys.argv.remove("--uninstall")
while "--build-directory" in sys.argv:
    idx = sys.argv.index("--build-directory")
    del sys.argv[idx:idx + 2]

package_name = "lerobot_robot_openflex_follower_ros2"

readme_path = Path(__file__).resolve().with_name("README.md")
if readme_path.is_file():
    long_description = readme_path.read_text(encoding="utf-8")
else:
    long_description = (
        "A package for controlling OpenFlex robot with VR controller in ROS2 "
        "environment."
    )

setuptools.setup(
    name=package_name,
    version="0.0.1",
    author="OpenFlex Team",
    description="A package for controlling OpenFlex robot with VR controller in ROS2 environment.",
    long_description=long_description,
    long_description_content_type="text/markdown",
    packages=setuptools.find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    classifiers=[
        "Programming Language :: Python :: 3",
        "License :: Other/Proprietary License",
        "Operating System :: OS Independent",
    ],
    python_requires=">=3.8",
    install_requires=[
        "lerobot",
        "opencv-python",
        "PyYAML",
        "rclpy",
        "numpy>=1.21,<2.0",
    ],
)
