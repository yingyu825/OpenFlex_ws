# Motion Control Layer

This layer converts chassis velocity commands into steering angles and wheel speeds for the four swerve modules, and publishes wheel-based odometry.

## Package

- `swerve_controller`: ros2_control controller plugin with swerve inverse/forward kinematics, steering-angle optimization, wheel-speed limiting, synchronized slowdown, and second-order midpoint odometry.

## Interfaces

- Input: `geometry_msgs/Twist`, default topic `/cmd_vel`.
- Output: steering joint position commands and wheel joint velocity commands.
- Output: `/odom` and optional `odom -> base_link` TF.
- Debug: `/swerve_drive_controller/debug_states`.

The layer does not implement navigation planning, SLAM, sensor drivers, or hardware protocols.

