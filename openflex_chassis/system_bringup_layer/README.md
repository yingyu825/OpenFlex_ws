# System Bringup Layer

This layer assembles the robot model, hardware interface, controllers, sensors, and teleoperation/monitoring scripts into runnable system entrypoints.

## Package

- `swerve_bringup`: chassis launch files, controller-manager configuration, joint recording/plotting, teleoperation, VR, and waist-chassis coordination scripts.

## Main Entrypoints

- `swerve_bringup/launch/swerve_drive.launch.py`: launches robot description, ros2_control, joint state broadcaster, and the swerve drive controller.
- `swerve_bringup/launch/d435.launch.py`: launches D435-related configuration.

This layer assembles components; algorithm implementations stay in their own layers.

