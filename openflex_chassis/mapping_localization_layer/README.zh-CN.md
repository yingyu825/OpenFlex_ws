# 建图定位层

本层负责 LiDAR/IMU 建图、视觉-惯性-雷达建图、回环优化、地图精修、点云重定位和 `map -> odom` 校正。

## 包清单

- `fastlio2`: MID-360 LiDAR-inertial odometry，提供高频里程计、局部/全局点云和建图模式下的 `map -> odom`。
- `fast_livo(暂时未使用)`: LiDAR-inertial-visual mapping，结合 MID-360 与 D435，用于更丰富的建图链路。
- `pgo`: Pose Graph Optimization，基于关键帧、ScanContext、NDT/ICP 和 GTSAM iSAM2 做回环优化。
- `hba`: Hierarchical Bundle Adjustment，用于离线或服务触发的点云地图精修。
- `icp_registration`: 基于 PCD 地图的 NDT/ICP/ScanContext 重定位，发布平滑的 `map -> odom` 校正。

## 典型数据流

`livox_ros_driver2` 发布点云/IMU，`fastlio2` 或 `fast_livo` 估计局部运动和点云地图。建图时 `pgo` 接收 LIO 输出并优化关键帧；保存地图后 `hba` 可进一步精修。导航时 `icp_registration` 加载 PCD 地图，对实时点云做重定位并校正 TF。

## 启动入口
- `fastlio2/launch/lio_launch.py`
- `pgo/launch/pgo_launch.py`
- `hba/launch/hba_launch.py`
- `icp_registration/launch/icp.launch.py`