# 建图定位层技术说明

## 层级定位

建图定位层把传感器数据转化为可用于导航的位姿、地图和 TF。它的核心任务包括：

- 从 MID-360 点云和 IMU 估计连续运动。
- 在建图模式下生成全局点云地图。
- 通过回环检测和图优化抑制累计漂移。
- 用离线地图精修提升地图一致性。
- 在导航模式下把实时点云与已保存地图对齐，发布 `map -> odom`。

## `fastlio2`

本项目的 `fastlio2` 是 MID-360 LiDAR-inertial odometry。核心流程：

1. IMU 初始化：累计一定数量 IMU 数据，估计陀螺零偏和重力方向。
2. IMU 预积分/传播：用加速度和角速度预测状态。
3. 点云去畸变：根据点时间戳和 IMU 传播轨迹，把一帧扫描补偿到同一时刻。
4. 局部地图初始化：第一帧有效点云转到世界系后建立 ikd-Tree。
5. 迭代误差状态卡尔曼更新：用点到局部平面的残差修正位姿、速度、IMU bias 和外参。
6. 增量地图更新：把新点按 voxel 和最近邻策略加入 ikd-Tree。

### 点到平面残差

对当前点 `p`，在局部地图中搜索近邻点并拟合平面：

```text
n^T x + d = 0
residual = n^T p_world + d
```

算法把残差对状态增量线性化，形成信息矩阵和右端项，交给 IESKF 更新。

### 本项目修改

当前 `fastlio2` 不只是原始 LIO：

- 增加 `publish_map_odom` 建图模式，用于发布 `map -> odom`。
- 订阅 PGO offset，将回环修正叠加到高频 TF 中。
- 增加静止冻结 `map -> odom`，降低 IMU 噪声导致的 TF 微抖。
- 导航模式下支持 IMU body 到 `base_link` 的外参补偿，使 `/odom`、TF 和 `body_cloud` 对齐到底盘中心。
- `map -> odom` 在导航使用时约束为平面 x/y/yaw，固定 z 并去掉 roll/pitch，避免 3D LIO 姿态扰动影响 2D Nav2。

## `pgo`

`pgo` 做位姿图优化。它从 LIO 的点云和里程计中抽取关键帧，并用 GTSAM iSAM2 增量优化。

### 关键帧选择

当当前位姿相对上一关键帧的平移超过阈值，或旋转角超过阈值时，创建新关键帧。

### 图结构

- 第一个关键帧添加强先验。
- 相邻关键帧之间添加里程计 between factor。
- 回环检测成功后添加回环 between factor。

### 回环检测

本项目使用 ScanContext 生成极坐标描述子。回环流程：

1. 对当前关键帧生成 ScanContext。
2. 查找历史候选，并估计 yaw 差。
3. 构建候选附近目标子图和当前源子图。
4. 使用 ScanContext yaw 作为初值。
5. 先用 NDT 粗配准；若 NDT 失败则尝试 ICP。
6. 用 ICP 精配准并通过 fitness score 阈值判定是否接受。
7. 将相对约束加入 GTSAM 图并更新全局关键帧位姿。

### 本项目修改

- 回环修正不直接强改 LIO 节点内部状态，而是发布 `/pgo/offset`，由 `fastlio2` 合成到 `map -> odom`。
- 保存 ScanContext 数据库，供后续重定位使用。
- 全局地图构建时按 z 范围和 voxel 分辨率过滤，便于生成导航地图。
- 提供地图保存服务和 GUI 前端，服务接口来自基础模型与接口层。

## `icp_registration`

`icp_registration` 在导航时加载保存好的 PCD 地图，并将实时点云对齐到地图。

### 对齐策略

启动后可先等待 LIO/IMU 自同步，避免过早初始化。初始定位优先使用 ScanContext 数据库：

- 若存在 ScanContext 数据库和关键帧位姿，则用当前点云查找候选关键帧。
- 可结合 GPS map 位置做候选过滤。
- 对候选子图用 NDT 粗配准，再用 ICP 精配准。
- 若 ScanContext 数据不可用，则退回网格搜索初值加 ICP。

### TF 输出

重定位成功后计算并发布 `map -> odom`。为适配 Nav2，本项目默认启用平面约束：

- 保留 x、y、yaw。
- 丢弃 z、roll、pitch。
- 支持 TF 平滑过渡，避免定位跳变直接冲击控制器。

### 本项目修改

- 增加地图裁剪半径，只在估计位置附近取子图，降低 ICP 成本。
- 增加 LIO yaw jump 检测，结合轮式 odom 和 ICP score 做恢复。
- 增加 ICP yaw 与 wheel yaw 绝对偏差检测，发现漂移后触发双路恢复。
- 增加连续重定位间隔参数，可在导航中周期性纠偏。
- 对非有限点云做清洗，避免 PCL 配准异常。

## `hba`

`hba` 用于地图精修。它把关键帧点云和初始位姿组织成层级窗口，先在局部窗口内做 BA/LBA，再把局部结果转换为 GTSAM between factors，最后用 Levenberg-Marquardt 优化全局位姿。

核心思想：

- 点云先按 voxel 和局部窗口划分。
- 每个窗口估计相邻帧之间的约束和信息矩阵。
- 多层级逐步聚合，减少一次性全局优化的规模。
- 优化后重新按位姿拼接点云，得到更一致的地图。

本项目通过 `RefineMap` 和 `SavePoses` 服务触发地图精修和结果保存，便于建图后处理。

## `fast_livo`

`fast_livo` 提供 LiDAR-inertial-visual mapping。它在 LiDAR/IMU 前端基础上引入视觉帧、特征点、相机模型和稀疏视觉约束，可在结构明显但几何退化的场景补充约束。

本项目把它放在建图定位层，而不是工具层，因为它直接产生定位和地图结果；其依赖的相机模型和通用视觉数学库放在 `tools_common_layer`。

