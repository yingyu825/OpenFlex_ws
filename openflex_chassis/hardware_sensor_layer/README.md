# Hardware and Sensor Adapter Layer

This layer connects physical devices to the ROS 2 graph. It contains the chassis ros2_control hardware interface and the Livox MID-360 driver.

## Packages

- `swerve_hardware`: ros2_control `SystemInterface` for 4 RS06 steering motors and 4 UM integrated wheel motors.
- `livox_ros_driver2`: ROS 2 driver for Livox 3D LiDAR devices, used here for MID-360 point cloud and IMU input.

## Boundary

This layer handles device communication, protocol parsing, command conversion, state conversion, and sensor publishing. Kinematics, odometry fusion, mapping, localization, and navigation policies belong to upper layers.

## Hardware Conventions

- RS06 steering motors: CAN5, extended CAN frames, position command.
- UM wheel motors: CAN4, CANopen CiA402 Profile Velocity mode.
- UM encoder resolution defaults to 21-bit absolute position: `2097152` counts/rev.
- UM TPDO1 maps actual velocity `6069h` and actual position `6063h`.
- MID-360 data is consumed by the mapping and localization layer.

