# Navigation Layer

This layer contains Nav2 configuration, the path-tracking controller, obstacle input conversion, safety gates, GPS/replay helpers, and navigation monitoring tools.

## Packages

- `swerve_navigation`: Nav2 launch files, parameters, behavior trees, and helper scripts.
- `nmpc_controller`: Nav2 controller plugin implementing acados-based NMPC for the swerve chassis.
- `pointcloud_to_laserscan`: Converts 3D point clouds into 2D `LaserScan` data for Nav2 costmaps.

## Main Launch Entrypoints

- `swerve_navigation/launch/full_system.launch.py`
- `swerve_navigation/launch/mapping.launch.py`
- `swerve_navigation/launch/vla_replay.launch.py`
- `swerve_navigation/launch/vla_base_path_tracking.launch.py`

The navigation layer consumes maps, localization, and obstacle data, and outputs `/cmd_vel`.

