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

"""
VR teleop entrypoint for whole-body VLA recording.

Run this in a separate terminal after wholebody_vla_record.launch.py is up:

    ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py

Before replay/deployment, stop only this launch with Ctrl+C. The whole-body
hardware/controllers launched by wholebody_vla_record.launch.py stay alive.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    vr_max_linear_speed_arg = DeclareLaunchArgument(
        'vr_max_linear_speed',
        default_value='0.25',
        description='Recording-mode VR chassis max linear speed (m/s)',
    )
    vr_boost_linear_speed_arg = DeclareLaunchArgument(
        'vr_boost_linear_speed',
        default_value='0.25',
        description='Recording-mode VR chassis boost linear speed (m/s)',
    )
    vr_max_angular_speed_arg = DeclareLaunchArgument(
        'vr_max_angular_speed',
        default_value='0.3',
        description='Recording-mode VR chassis max angular speed (rad/s)',
    )
    vr_joystick_deadzone_arg = DeclareLaunchArgument(
        'vr_joystick_deadzone',
        default_value='0.15',
        description='Recording-mode VR joystick deadzone (0-1)',
    )
    vr_linear_expo_arg = DeclareLaunchArgument(
        'vr_linear_expo',
        default_value='2.0',
        description='Recording-mode VR linear joystick expo, >1 makes small stick motion finer',
    )
    vr_angular_expo_arg = DeclareLaunchArgument(
        'vr_angular_expo',
        default_value='2.5',
        description='Recording-mode VR angular joystick expo, >1 makes small stick rotation finer',
    )
    enable_joystick_control_arg = DeclareLaunchArgument(
        'enable_joystick_control',
        default_value='true',
        description='Enable VR joystick chassis control',
    )
    enable_button_lift_arg = DeclareLaunchArgument(
        'enable_button_lift',
        default_value='true',
        description='Enable VR button lift control',
    )
    enable_head_teleop_arg = DeclareLaunchArgument(
        'enable_head_teleop',
        default_value='true',
        description='Enable VR head teleop',
    )
    head_startup_home_enabled_arg = DeclareLaunchArgument(
        'head_startup_home_enabled',
        default_value='false',
        description='Automatically home the head when the VR head teleop node starts',
    )
    enable_waist_control_arg = DeclareLaunchArgument(
        'enable_waist_control',
        default_value='false',
        description='Enable waist pose chassis/lift control',
    )
    arm_teleop_config_file_arg = DeclareLaunchArgument(
        'arm_teleop_config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('openarmx_teleop_vr'),
            'config',
            'teleop_params.yaml',
        ]),
        description='Arm VR teleop parameter file',
    )
    button_a_homing_enabled_arg = DeclareLaunchArgument(
        'button_a_homing_enabled',
        default_value='true',
        description='Enable right A button as arm homing toggle.',
    )
    reanchor_hold_cycles_arg = DeclareLaunchArgument(
        'reanchor_hold_cycles',
        default_value='5',
        description='Control cycles to suppress arm commands after panel override release for re-anchoring.',
    )
    left_axis_matrix_arg = DeclareLaunchArgument(
        'left_axis_matrix',
        default_value='[0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0]',
        description='Left controller position axis mapping matrix',
    )
    right_axis_matrix_arg = DeclareLaunchArgument(
        'right_axis_matrix',
        default_value='[0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0]',
        description='Right controller position axis mapping matrix',
    )
    left_orientation_matrix_arg = DeclareLaunchArgument(
        'left_orientation_matrix',
        default_value='[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]',
        description='Left controller orientation axis mapping matrix',
    )
    right_orientation_matrix_arg = DeclareLaunchArgument(
        'right_orientation_matrix',
        default_value='[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]',
        description='Right controller orientation axis mapping matrix',
    )

    vr_teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('openarmx_integrated_bringup'),
                'launch',
                'integrated_vr_teleop.launch.py',
            ])
        ),
        launch_arguments={
            'enable_joystick_control': LaunchConfiguration('enable_joystick_control'),
            'enable_button_lift': LaunchConfiguration('enable_button_lift'),
            'enable_head_teleop': LaunchConfiguration('enable_head_teleop'),
            'head_startup_home_enabled': LaunchConfiguration('head_startup_home_enabled'),
            'enable_waist_control': LaunchConfiguration('enable_waist_control'),
            'max_linear_speed': LaunchConfiguration('vr_max_linear_speed'),
            'boost_linear_speed': LaunchConfiguration('vr_boost_linear_speed'),
            'max_angular_speed': LaunchConfiguration('vr_max_angular_speed'),
            'joystick_deadzone': LaunchConfiguration('vr_joystick_deadzone'),
            'linear_expo': LaunchConfiguration('vr_linear_expo'),
            'angular_expo': LaunchConfiguration('vr_angular_expo'),
            'arm_teleop_config_file': LaunchConfiguration('arm_teleop_config_file'),
            'button_a_homing_enabled': LaunchConfiguration('button_a_homing_enabled'),
            'reanchor_hold_cycles': LaunchConfiguration('reanchor_hold_cycles'),
            'left_axis_matrix': LaunchConfiguration('left_axis_matrix'),
            'right_axis_matrix': LaunchConfiguration('right_axis_matrix'),
            'left_orientation_matrix': LaunchConfiguration('left_orientation_matrix'),
            'right_orientation_matrix': LaunchConfiguration('right_orientation_matrix'),
        }.items(),
    )

    return LaunchDescription([
        vr_max_linear_speed_arg,
        vr_boost_linear_speed_arg,
        vr_max_angular_speed_arg,
        vr_joystick_deadzone_arg,
        vr_linear_expo_arg,
        vr_angular_expo_arg,
        enable_joystick_control_arg,
        enable_button_lift_arg,
        enable_head_teleop_arg,
        head_startup_home_enabled_arg,
        enable_waist_control_arg,
        arm_teleop_config_file_arg,
        button_a_homing_enabled_arg,
        reanchor_hold_cycles_arg,
        left_axis_matrix_arg,
        right_axis_matrix_arg,
        left_orientation_matrix_arg,
        right_orientation_matrix_arg,
        LogInfo(msg='[VLA VR Teleop] Starting standalone VR teleop. Stop this launch before replay.'),
        vr_teleop,
    ])
