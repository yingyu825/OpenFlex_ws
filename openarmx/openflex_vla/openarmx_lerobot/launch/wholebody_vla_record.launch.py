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
全身 VLA 数据采集一键启动

启动顺序:
  1. 集成机器人硬件 (底盘+双臂+升降台+头部) — integrated_robot_bringup
  2. Livox MID-360 LiDAR 驱动
  3. FAST-LIO2 SLAM (默认仅里程计；传入地图参数时启用 ICP 定位)
  4. 相机发布 (D405 × 2 + D435i + D435)
  5. VR 遥操默认不随全身系统启动；需要时用独立 launch 单独启动/关闭

启动后在另一个终端运行 lerobot-record 即可录制数据。
如需让 `odom_x / odom_y / odom_theta` 在每个 episode 开始时精确归零，
请使用本地补丁版
`~/openflex_all/openflex_ws/scripts/lerobot_record_openflex.py`。

使用方法:
    # 真实硬件 (默认)
    ros2 launch openarmx_lerobot wholebody_vla_record.launch.py

    # 仿真测试 (无真实 CAN)
    ros2 launch openarmx_lerobot wholebody_vla_record.launch.py use_fake_hardware:=true

    # 不启动 RViz
    ros2 launch openarmx_lerobot wholebody_vla_record.launch.py use_rviz:=false

    # 数据采集时启用已有地图定位
    export MAP_NAME=your_map
    ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
      pcd_path:="$HOME/MID_360_nav/openflex_maps/3d/$MAP_NAME/map.pcd" \
      map_yaml:="$HOME/MID_360_nav/openflex_maps/2d/$MAP_NAME/map.yaml" \
      initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"

    # 单独启动 VR 遥操；录制完成或 replay 前只需要 Ctrl+C 这个终端
    ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py

    # 录制模式下调整 VR 底盘速度
    ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py \
      vr_max_linear_speed:=0.2 \
      vr_boost_linear_speed:=0.35 \
      vr_max_angular_speed:=0.5 \
      vr_linear_expo:=2.0 \
      vr_angular_expo:=2.5

录制数据:
    lerobot-record \\
      --robot.type=openflex_follower_ros2 \\
      --robot.skip_send_action=true \\
      --robot.ros2.enable_base=true \\
      --robot.ros2.enable_head=true \\
      --robot.ros2.enable_lift=true \\
      --robot.ros2.odom_topic=/fastlio2/lio_odom \\
      --robot.ros2.base_action_mode=pose \\
      --teleop.type=openflex_leader_ros2 \\
      --teleop.ros2.enable_base=true \\
      --teleop.ros2.enable_head=true \\
      --teleop.ros2.enable_lift=true \\
      --teleop.ros2.odom_topic=/fastlio2/lio_odom \\
      --teleop.ros2.base_action_mode=pose \\
      --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp \\
      --dataset.num_episodes=50 \\
      --dataset.fps=15 \\
      --dataset.episode_time_s=60 \\
      --dataset.single_task="Walk to the table and pick up the cup"
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _expand_path(raw: str) -> str:
    return os.path.abspath(os.path.expandvars(os.path.expanduser(raw.strip())))


def _str_to_bool(raw: str) -> bool:
    return raw.strip().lower() in ('true', '1', 'yes', 'on')


def _launch_value(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def _load_vr_recording_defaults():
    defaults = {
        'max_linear_speed': 0.25,
        'boost_linear_speed': 0.25,
        'max_angular_speed': 0.3,
        'joystick_deadzone': 0.15,
        'linear_expo': 2.0,
        'angular_expo': 2.5,
    }
    config_path = os.path.join(
        get_package_share_directory('openarmx_integrated_bringup'),
        'config',
        'vr_teleop.yaml',
    )
    try:
        with open(config_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        params = data.get('vr_teleop_recording_defaults', {}).get('ros__parameters', {})
        for key in defaults:
            if key in params:
                defaults[key] = params[key]
    except Exception as exc:
        print(f'[wholebody_vla_record] Failed to load {config_path}, using built-in VR defaults: {exc}')
    return {key: _launch_value(value) for key, value in defaults.items()}


def _setup_optional_map_localization(context, *args, **kwargs):
    pcd_path_raw = LaunchConfiguration('pcd_path').perform(context).strip()
    map_yaml_raw = LaunchConfiguration('map_yaml').perform(context).strip()
    initial_pose_raw = LaunchConfiguration('initial_pose').perform(context).strip()

    provided = {
        'pcd_path': bool(pcd_path_raw),
        'map_yaml': bool(map_yaml_raw),
        'initial_pose': bool(initial_pose_raw),
    }
    if not any(provided.values()):
        return []

    missing = [name for name, value in provided.items() if not value]
    if missing:
        raise RuntimeError(
            '地图定位需要同时提供 pcd_path、map_yaml、initial_pose；'
            f'当前缺少: {", ".join(missing)}。不使用地图定位时请三者均留空。'
        )

    if not _str_to_bool(LaunchConfiguration('enable_slam').perform(context)):
        raise RuntimeError('地图定位依赖 FAST-LIO2，请保持 enable_slam:=true')

    pcd_path = _expand_path(pcd_path_raw)
    map_yaml = _expand_path(map_yaml_raw)
    if not os.path.isfile(pcd_path):
        raise RuntimeError(f'pcd_path 不存在或不可读: {pcd_path}')
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'map_yaml 不存在或不可读: {map_yaml}')

    import yaml as _yaml

    try:
        initial_pose = _yaml.safe_load(initial_pose_raw)
        if not isinstance(initial_pose, list) or len(initial_pose) != 6:
            raise ValueError
        initial_pose = [float(value) for value in initial_pose]
    except Exception as exc:
        raise RuntimeError(
            f'initial_pose 必须为 6 元素列表 [x,y,z,roll,pitch,yaw]，当前值: {initial_pose_raw}'
        ) from exc

    icp_config = os.path.join(
        get_package_share_directory('icp_registration'),
        'config',
        'icp.yaml',
    )

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'yaml_filename': map_yaml,
        }],
    )
    map_server_lifecycle = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_vla_map',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    icp_registration = Node(
        package='icp_registration',
        executable='icp_registration_node',
        parameters=[
            icp_config,
            {
                'pcd_path': pcd_path,
                'use_sim_time': False,
                'map_frame_id': 'map',
                'odom_frame_id': 'odom',
                'base_frame_id': 'base_link',
                'laser_frame_id': 'base_link',
                'pointcloud_topic': '/fastlio2/body_cloud',
                'initial_pose': initial_pose,
            },
        ],
        output='screen',
    )

    return [
        LogInfo(msg='[VLA Record] Optional map localization enabled: starting map_server + ICP.'),
        map_server_node,
        map_server_lifecycle,
        TimerAction(
            period=12.0,
            actions=[
                LogInfo(msg='[VLA Record] Starting ICP map localization...'),
                icp_registration,
            ],
        ),
    ]


def generate_launch_description():
    vr_recording_defaults = _load_vr_recording_defaults()

    # ========================================================================
    # Launch arguments
    # ========================================================================
    use_fake_hardware_arg = DeclareLaunchArgument(
        'use_fake_hardware', default_value='false',
        description='Use fake hardware (no real CAN)')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz')

    # Chassis CAN
    chassis_steering_can_arg = DeclareLaunchArgument(
        'chassis_steering_can', default_value='can5',
        description='CAN interface for chassis steering motors')
    chassis_driving_can_arg = DeclareLaunchArgument(
        'chassis_driving_can', default_value='can4',
        description='CAN interface for chassis driving motors')

    # Arm CAN
    left_arm_can_arg = DeclareLaunchArgument(
        'left_arm_can', default_value='can1')
    right_arm_can_arg = DeclareLaunchArgument(
        'right_arm_can', default_value='can0')

    # Lift / Head CAN
    lift_can_arg = DeclareLaunchArgument('lift_can', default_value='can3')
    head_can_arg = DeclareLaunchArgument('head_can', default_value='can2')

    # Lift homing
    auto_homing_arg = DeclareLaunchArgument(
        'auto_homing', default_value='false',
        description='Auto-home lift on startup')

    # SLAM toggle
    enable_slam_arg = DeclareLaunchArgument(
        'enable_slam', default_value='true',
        description='Enable FAST-LIO2 SLAM for high-precision odom')

    pcd_path_arg = DeclareLaunchArgument(
        'pcd_path', default_value='',
        description='Optional ICP 3D PCD map path. Provide with map_yaml and initial_pose to enable map localization.')

    map_yaml_arg = DeclareLaunchArgument(
        'map_yaml', default_value='',
        description='Optional 2D map YAML path. Provide with pcd_path and initial_pose to enable map localization.')

    initial_pose_arg = DeclareLaunchArgument(
        'initial_pose', default_value='',
        description='Optional ICP initial pose [x,y,z,roll,pitch,yaw]. Provide with pcd_path and map_yaml to enable map localization.')

    # VR teleop toggle. Default is false so VR can be stopped independently
    # without shutting down hardware controllers.
    enable_vr_teleop_arg = DeclareLaunchArgument(
        'enable_vr_teleop', default_value='false',
        description='Compatibility toggle for embedded VR teleop. Prefer wholebody_vr_teleop.launch.py.')

    vr_config_file_arg = DeclareLaunchArgument(
        'vr_config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('openarmx_integrated_bringup'),
            'config',
            'vr_teleop.yaml',
        ]),
        description='Whole-body VR teleop parameter file')

    # VR joystick speed tuning for recording mode
    vr_max_linear_speed_arg = DeclareLaunchArgument(
        'vr_max_linear_speed', default_value=vr_recording_defaults['max_linear_speed'],
        description='Recording-mode VR chassis max linear speed (m/s)')

    vr_boost_linear_speed_arg = DeclareLaunchArgument(
        'vr_boost_linear_speed', default_value=vr_recording_defaults['boost_linear_speed'],
        description='Recording-mode VR chassis boost linear speed (m/s)')

    vr_max_angular_speed_arg = DeclareLaunchArgument(
        'vr_max_angular_speed', default_value=vr_recording_defaults['max_angular_speed'],
        description='Recording-mode VR chassis max angular speed (rad/s)')

    vr_joystick_deadzone_arg = DeclareLaunchArgument(
        'vr_joystick_deadzone', default_value=vr_recording_defaults['joystick_deadzone'],
        description='Recording-mode VR joystick deadzone (0-1)')

    vr_linear_expo_arg = DeclareLaunchArgument(
        'vr_linear_expo', default_value=vr_recording_defaults['linear_expo'],
        description='Recording-mode VR linear joystick expo, >1 makes small stick motion finer')

    vr_angular_expo_arg = DeclareLaunchArgument(
        'vr_angular_expo', default_value=vr_recording_defaults['angular_expo'],
        description='Recording-mode VR angular joystick expo, >1 makes small stick rotation finer')

    optional_map_localization = OpaqueFunction(function=_setup_optional_map_localization)

    # ========================================================================
    # 1. Integrated robot hardware (chassis + arms + lift + head)
    #    Delay: 0s
    # ========================================================================
    log_step1 = LogInfo(msg='[VLA Record] Step 1/4: Starting integrated robot hardware...')

    integrated_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('openarmx_integrated_bringup'),
                'launch',
                'integrated_robot_bringup.launch.py',
            ])
        ),
        launch_arguments={
            'use_fake_hardware': LaunchConfiguration('use_fake_hardware'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'chassis_steering_can': LaunchConfiguration('chassis_steering_can'),
            'chassis_driving_can': LaunchConfiguration('chassis_driving_can'),
            'left_arm_can': LaunchConfiguration('left_arm_can'),
            'right_arm_can': LaunchConfiguration('right_arm_can'),
            'lift_can': LaunchConfiguration('lift_can'),
            'head_can': LaunchConfiguration('head_can'),
            'auto_homing': LaunchConfiguration('auto_homing'),
        }.items(),
    )

    # ========================================================================
    # 2. Livox MID-360 LiDAR driver
    #    Delay: 5s (wait for robot_state_publisher / TF tree)
    # ========================================================================
    log_step2 = TimerAction(
        period=5.0,
        actions=[LogInfo(msg='[VLA Record] Step 2/4: Starting Livox MID-360 LiDAR driver...')],
        condition=IfCondition(LaunchConfiguration('enable_slam')),
    )

    livox_driver = TimerAction(
        period=5.0,
        actions=[Node(
            package='livox_ros_driver2',
            executable='livox_ros_driver2_node',
            name='livox_lidar_publisher',
            output='screen',
            parameters=[{
                'xfer_format': 1,
                'multi_topic': 0,
                'data_src': 0,
                'publish_freq': 10.0,
                'output_data_type': 0,
                'frame_id': 'livox_frame',
                'user_config_path': PathJoinSubstitution([
                    FindPackageShare('livox_ros_driver2'),
                    'config',
                    'MID360_config.json',
                ]),
                'cmdline_bd_code': 'livox0000000001',
            }],
            condition=IfCondition(LaunchConfiguration('enable_slam')),
        )],
    )

    # ========================================================================
    # 3. FAST-LIO2 SLAM (odom only, no navigation / ICP / Nav2)
    #    Delay: 8s (wait for Livox to stabilize)
    # ========================================================================
    log_step3 = TimerAction(
        period=8.0,
        actions=[LogInfo(msg='[VLA Record] Step 3/4: Starting FAST-LIO2 SLAM (odom only, no navigation)...')],
        condition=IfCondition(LaunchConfiguration('enable_slam')),
    )

    fast_lio2_slam = TimerAction(
        period=8.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('fast_livo'),
                    'launch',
                    'swerve_lio.launch.py',
                ])
            ),
            launch_arguments={
                'namespace': 'fastlio2',
                'core_params_file': PathJoinSubstitution([
                    FindPackageShare('fast_livo'),
                    'config',
                    'livo_navigation.yaml',
                ]),
                'bridge_params_file': PathJoinSubstitution([
                    FindPackageShare('fast_livo'),
                    'config',
                    'bridge_navigation.yaml',
                ]),
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_slam')),
        )],
    )

    # ========================================================================
    # 4. Cameras (D405 × 2 + D435i + D435)
    #    Delay: 10s (not dependent on SLAM, just spacing out USB bandwidth)
    # ========================================================================
    log_step4 = TimerAction(
        period=10.0,
        actions=[LogInfo(msg='[VLA Record] Step 4/4: Starting cameras (D405 × 2 + D435i + D435)...')]
    )

    cameras = TimerAction(
        period=10.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('openarmx_lerobot'),
                    'launch',
                    'camera_publisher.launch.py',
                ])
            ),
        )],
    )

    # ========================================================================
    # Optional embedded VR teleop kept for backward compatibility.
    # Prefer launching wholebody_vr_teleop.launch.py in a separate terminal.
    # ========================================================================
    log_step5 = TimerAction(
        period=15.0,
        actions=[LogInfo(msg='[VLA Record] Optional: Starting embedded VR teleop...')],
        condition=IfCondition(LaunchConfiguration('enable_vr_teleop')),
    )

    vr_teleop = TimerAction(
        period=15.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('openarmx_integrated_bringup'),
                    'launch',
                    'integrated_vr_teleop.launch.py',
                ])
            ),
            launch_arguments={
                'vr_config_file': LaunchConfiguration('vr_config_file'),
                'enable_joystick_control': 'true',
                'enable_button_lift': 'true',
                'enable_head_teleop': 'true',
                'max_linear_speed': LaunchConfiguration('vr_max_linear_speed'),
                'boost_linear_speed': LaunchConfiguration('vr_boost_linear_speed'),
                'max_angular_speed': LaunchConfiguration('vr_max_angular_speed'),
                'joystick_deadzone': LaunchConfiguration('vr_joystick_deadzone'),
                'linear_expo': LaunchConfiguration('vr_linear_expo'),
                'angular_expo': LaunchConfiguration('vr_angular_expo'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_vr_teleop')),
        )],
    )

    # ========================================================================
    # Ready message
    # ========================================================================
    ready_msg = TimerAction(
        period=20.0,
        actions=[LogInfo(msg='\n'
            '============================================================\n'
            '[VLA Record] All nodes launched! System should be ready.\n'
            '\n'
            'Checklist:\n'
            '  1. Verify /joint_states:  ros2 topic hz /joint_states\n'
            '  2. Verify LiDAR odom:     ros2 topic hz /fastlio2/lio_odom\n'
            '  3. Verify cameras:        ros2 topic hz /cam_left/color/image\n'
            '  4. If map localization enabled, verify TF: ros2 run tf2_ros tf2_echo map odom\n'
            '  5. Start VR teleop:        ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py\n'
            '  6. Stop VR before replay:  Ctrl+C only the VR teleop terminal\n'
            '  7. For replay support:     ./scripts/start_vla_replay.sh\n'
            '  8. Static VLA base check:  python3 scripts/check_openflex_vla_base_config.py\n'
            '\n'
            'Then start recording in another terminal:\n'
            '  Note: use the patched local LeRobot recorder at\n'
            '        ~/openflex_all/openflex_ws/scripts/lerobot_record_openflex.py\n'
            '        if you need episode-relative odom reset hooks or teleop-driven action schema.\n'
            '  lerobot-record \\\n'
            '    --robot.type=openflex_follower_ros2 \\\n'
            '    --robot.skip_send_action=true \\\n'
            '    --robot.ros2.enable_base=true \\\n'
            '    --robot.ros2.enable_head=true \\\n'
            '    --robot.ros2.enable_lift=true \\\n'
            '    --robot.ros2.odom_topic=/fastlio2/lio_odom \\\n'
            '    --robot.ros2.base_action_mode=pose \\\n'
            '    --teleop.type=openflex_leader_ros2 \\\n'
            '    --teleop.ros2.enable_base=true \\\n'
            '    --teleop.ros2.enable_head=true \\\n'
            '    --teleop.ros2.enable_lift=true \\\n'
            '    --teleop.ros2.odom_topic=/fastlio2/lio_odom \\\n'
            '    --teleop.ros2.base_action_mode=pose \\\n'
            '    --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp \\\n'
            '    --dataset.num_episodes=50 \\\n'
            '    --dataset.fps=15 \\\n'
            '    --dataset.episode_time_s=60 \\\n'
            '    --dataset.single_task="Walk to the table and pick up the cup"\n'
            '\n'
            'For replay/deployment, stop the separate VR teleop launch if it is running, then run:\n'
            '  ./scripts/start_vla_replay.sh\n'
            '  ./scripts/lerobot-replay-openflex.sh --robot.type=openflex_follower_ros2 '
            '--robot.skip_send_action=false --robot.ros2.enable_base=true '
            '--robot.ros2.enable_head=true --robot.ros2.enable_lift=true '
            '--robot.ros2.odom_topic=/fastlio2/lio_odom '
            '--robot.ros2.base_action_mode=pose '
            '--robot.ros2.base_path_coordinate_mode=episode_local '
            '--robot.ros2.base_path_topic=/vla/base_path '
            '--robot.ros2.base_path_frame_id=odom '
            '--dataset.repo_id=local/openflex_base_vla_test --dataset.episode=0\n'
            '============================================================\n'
        )],
    )

    return LaunchDescription([
        # Arguments
        use_fake_hardware_arg,
        use_rviz_arg,
        chassis_steering_can_arg,
        chassis_driving_can_arg,
        left_arm_can_arg,
        right_arm_can_arg,
        lift_can_arg,
        head_can_arg,
        auto_homing_arg,
        enable_slam_arg,
        pcd_path_arg,
        map_yaml_arg,
        initial_pose_arg,
        enable_vr_teleop_arg,
        vr_config_file_arg,
        vr_max_linear_speed_arg,
        vr_boost_linear_speed_arg,
        vr_max_angular_speed_arg,
        vr_joystick_deadzone_arg,
        vr_linear_expo_arg,
        vr_angular_expo_arg,

        # Step 1: Integrated robot hardware
        log_step1,
        integrated_bringup,

        # Step 2: Livox LiDAR
        log_step2,
        livox_driver,

        # Step 3: FAST-LIO2 SLAM
        log_step3,
        fast_lio2_slam,
        optional_map_localization,

        # Step 4: Cameras
        log_step4,
        cameras,

        # Step 5: VR teleop
        log_step5,
        vr_teleop,

        # Ready
        ready_msg,
    ])
