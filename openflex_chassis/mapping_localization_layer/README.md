# Mapping and Localization Layer

This layer provides LiDAR/IMU mapping, LiDAR-inertial-visual mapping, loop-closure optimization, map refinement, point-cloud relocalization, and `map -> odom` correction.

## Packages

- `fastlio2`: MID-360 LiDAR-inertial odometry for high-rate odometry, point-cloud mapping, and mapping-mode `map -> odom`.
- `fast_livo（not used）`: LiDAR-inertial-visual mapping with MID-360 and D435.
- `pgo`: Pose graph optimization using keyframes, ScanContext, NDT/ICP, and GTSAM iSAM2.
- `hba`: Hierarchical bundle adjustment for offline or service-triggered map refinement.
- `icp_registration`: PCD-map relocalization with NDT/ICP/ScanContext and smoothed `map -> odom` correction.

## Typical Flow

`livox_ros_driver2` provides point cloud and IMU data. `fastlio2` or `fast_livo` estimates local motion and builds point clouds. During mapping, `pgo` optimizes keyframes with loop closures. Saved maps can be refined by `hba`. During navigation, `icp_registration` loads the PCD map and aligns live point clouds to correct localization.

