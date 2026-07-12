#!/usr/bin/env python3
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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_controller = LaunchConfiguration("robot_controller", default="forward_position_controller")
    control_mode = LaunchConfiguration("control_mode", default="mit")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware", default="true")

    # Teleop defaults for the OpenFlex Pico relative bridge.
    try:
        openarmx_description_share = get_package_share_directory("openarmx_description")
        default_urdf = os.path.join(openarmx_description_share, "urdf", "robot", "openarmx_robot.urdf")
    except Exception:
        default_urdf = os.path.expanduser("~/openflex_all/openflex_ws/src/openarmx/openarmx_description/urdf/robot/openarmx_robot.urdf")

    urdf_path = LaunchConfiguration("urdf_path", default=default_urdf)
    control_rate = LaunchConfiguration("control_rate", default="100.0")
    grip_threshold = LaunchConfiguration("grip_threshold", default="0.5")
    resync_threshold_deg = LaunchConfiguration("resync_threshold_deg", default="5.0")
    ik_iterations = LaunchConfiguration("ik_iterations", default="3")
    sync_joint_states_each_cycle = LaunchConfiguration("sync_joint_states_each_cycle", default="true")
    button_a_homing_enabled = LaunchConfiguration("button_a_homing_enabled", default="true")
    reanchor_hold_cycles = LaunchConfiguration("reanchor_hold_cycles", default="5")
    max_step_deg_joint1_2 = LaunchConfiguration("max_step_deg_joint1_2", default="8.0")
    max_step_deg_joint3_4 = LaunchConfiguration("max_step_deg_joint3_4", default="5.0")
    max_step_deg_joint5_7 = LaunchConfiguration("max_step_deg_joint5_7", default="5.0")
    threshold_deg_joint1_2 = LaunchConfiguration("threshold_deg_joint1_2", default="4.0")
    threshold_deg_joint3_4 = LaunchConfiguration("threshold_deg_joint3_4", default="12.0")
    threshold_deg_joint5_7 = LaunchConfiguration("threshold_deg_joint5_7", default="12.0")
    home_step_deg = LaunchConfiguration("home_step_deg", default="8.0")
    left_pose_topic = LaunchConfiguration("left_pose_topic", default="/pico_left_controller/pose")
    right_pose_topic = LaunchConfiguration("right_pose_topic", default="/pico_right_controller/pose")
    left_grip_topic = LaunchConfiguration("left_grip_topic", default="/pico_left_controller/grip")
    right_grip_topic = LaunchConfiguration("right_grip_topic", default="/pico_right_controller/grip")
    left_trigger_topic = LaunchConfiguration("left_trigger_topic", default="/pico_left_controller/trigger")
    right_trigger_topic = LaunchConfiguration("right_trigger_topic", default="/pico_right_controller/trigger")

    bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("openarmx_bringup"), "launch", "openarmx.bimanual.launch.py")
        ),
        launch_arguments={
            "robot_controller": robot_controller,
            "control_mode": control_mode,
            "use_fake_hardware": use_fake_hardware,
        }.items(),
    )

    pico_bridge = Node(
        package="pico_pose_bridge",
        executable="pico_pose_bridge_node",
        name="pico_pose_bridge",
        output="screen",
        parameters=[{
            "listen_port": 5100,
            "button_a_topic": "/pico_right_controller/button_a",
            "button_b_topic": "/pico_right_controller/button_b",
            "button_x_topic": "/pico_left_controller/button_x",
            "button_y_topic": "/pico_left_controller/button_y",
        }],
    )

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("openarmx_teleop_vr"), "launch", "teleop_vr.launch.py")
        ),
        launch_arguments={
            "urdf_path": urdf_path,
            "control_rate": control_rate,
            "grip_threshold": grip_threshold,
            "resync_threshold_deg": resync_threshold_deg,
            "ik_iterations": ik_iterations,
            "sync_joint_states_each_cycle": sync_joint_states_each_cycle,
            "button_a_homing_enabled": button_a_homing_enabled,
            "reanchor_hold_cycles": reanchor_hold_cycles,
            "max_step_deg_joint1_2": max_step_deg_joint1_2,
            "max_step_deg_joint3_4": max_step_deg_joint3_4,
            "max_step_deg_joint5_7": max_step_deg_joint5_7,
            "threshold_deg_joint1_2": threshold_deg_joint1_2,
            "threshold_deg_joint3_4": threshold_deg_joint3_4,
            "threshold_deg_joint5_7": threshold_deg_joint5_7,
            "home_step_deg": home_step_deg,
            "left_pose_topic": left_pose_topic,
            "right_pose_topic": right_pose_topic,
            "left_grip_topic": left_grip_topic,
            "right_grip_topic": right_grip_topic,
            "left_trigger_topic": left_trigger_topic,
            "right_trigger_topic": right_trigger_topic,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_controller", default_value="forward_position_controller"),
            DeclareLaunchArgument("control_mode", default_value="mit"),
            DeclareLaunchArgument("use_fake_hardware", default_value="true"),
            DeclareLaunchArgument("urdf_path", default_value=default_urdf),
            DeclareLaunchArgument("control_rate", default_value="100.0"),
            DeclareLaunchArgument("grip_threshold", default_value="0.5"),
            DeclareLaunchArgument("resync_threshold_deg", default_value="5.0"),
            DeclareLaunchArgument("ik_iterations", default_value="3"),
            DeclareLaunchArgument("sync_joint_states_each_cycle", default_value="true"),
            DeclareLaunchArgument("button_a_homing_enabled", default_value="true"),
            DeclareLaunchArgument("reanchor_hold_cycles", default_value="5"),
            DeclareLaunchArgument("max_step_deg_joint1_2", default_value="8.0"),
            DeclareLaunchArgument("max_step_deg_joint3_4", default_value="5.0"),
            DeclareLaunchArgument("max_step_deg_joint5_7", default_value="5.0"),
            DeclareLaunchArgument("threshold_deg_joint1_2", default_value="4.0"),
            DeclareLaunchArgument("threshold_deg_joint3_4", default_value="12.0"),
            DeclareLaunchArgument("threshold_deg_joint5_7", default_value="12.0"),
            DeclareLaunchArgument("home_step_deg", default_value="8.0"),
            DeclareLaunchArgument("left_pose_topic", default_value="/pico_left_controller/pose"),
            DeclareLaunchArgument("right_pose_topic", default_value="/pico_right_controller/pose"),
            DeclareLaunchArgument("left_grip_topic", default_value="/pico_left_controller/grip"),
            DeclareLaunchArgument("right_grip_topic", default_value="/pico_right_controller/grip"),
            DeclareLaunchArgument("left_trigger_topic", default_value="/pico_left_controller/trigger"),
            DeclareLaunchArgument("right_trigger_topic", default_value="/pico_right_controller/trigger"),
            bringup_launch,
            pico_bridge,
            teleop_launch,
        ]
    )
