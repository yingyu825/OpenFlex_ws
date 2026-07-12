# 工具与通用依赖层技术说明

## 层级定位

工具与通用依赖层保存跨算法复用的基础能力。它们通常被建图、定位或导航层调用，但本身不是系统主流程入口。

## `vikit_common`

`vikit_common` 提供视觉 SLAM/VO 常用基础组件：

- 相机抽象模型 `AbstractCamera`。
- 像素到单位 bearing vector 的投影。
- 世界点到像素坐标的反投影。
- 图像金字塔、patch 评分、图像对齐和几何辅助。
- 非线性最小二乘求解器工具。

这些能力服务于 `fast_livo` 中的视觉约束和相机相关计算。

## `vikit_ros`

`vikit_ros` 把 vikit 的几何和相机工具接入 ROS 2：

- 参数读取。
- 相机模型加载。
- 可视化和输出辅助。
- 与 TF、OpenCV、Eigen、Sophus 等库连接。

## `vikit_py`

`vikit_py` 提供 Python 侧工具：

- 轨迹对齐。
- 常用数学变换。
- ROS 节点辅助。
- CPU 信息和深度图处理工具。

它更适合离线分析、数据检查和脚本化处理。

## `pcd2pgm`

`pcd2pgm` 将 PCD 点云地图转换为 2D `nav_msgs/OccupancyGrid`。核心算法：

1. 读取 PCD 文件。
2. z 轴 PassThrough 过滤，保留指定高度区间。
3. RadiusOutlierRemoval 去除孤立点。
4. 根据 x/y 范围和 `map_resolution` 创建 occupancy grid。
5. 将落入栅格的点标记为 occupied。
6. 使用 transient local + reliable QoS 发布地图。

### 本项目修改

- 支持直接传入 `pcd_path`，不再只能通过目录和文件名拼接。
- 读取前检查 PCD 文件可读性，失败时抛出明确错误。
- 作为组件节点注册，可被 launch 或组件容器复用。

`pgo` 包内也有更完整的 `pcd_to_nav2_map` 和 GUI，用于生成 `map.pgm`、`map.yaml` 并手工修图；`pcd2pgm` 更偏运行期或简单转换。

