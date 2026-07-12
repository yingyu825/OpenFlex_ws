# 导航层技术说明

## 层级定位

导航层把定位、地图和障碍物输入转化为底盘速度命令。它主要围绕 Nav2 搭建：

- 全局规划：Nav2 SmacPlanner2D。
- 局部控制：自定义 `nmpc_controller::NmpcController`。
- 代价地图：静态地图 + 点云转 LaserScan 障碍层 + inflation。
- 行为树：平滑路径后跟踪，减少重复规划抖动。
- 安全辅助：速度安全门、odom mux、VLA/replay 辅助脚本、监控 GUI。

## `nmpc_controller`

`nmpc_controller` 是 Nav2 controller 插件，状态、控制量和参数如下：

```text
state x = [px, py, theta, vx, vy, omega]
control u = [ax, ay, alpha]
params p = [xref(6), costmap_cost]
```

连续模型：

```text
dpx = vx*cos(theta) - vy*sin(theta)
dpy = vx*sin(theta) + vy*cos(theta)
dtheta = omega
dvx = ax
dvy = ay
domega = alpha
```

该模型天然支持舵轮全向运动：`vx` 和 `vy` 是车体系速度，`theta` 表示车体朝向。

### 优化问题

acados 生成的求解器使用：

- SQP_RTI 非线性优化。
- HPIPM 部分 condensing QP 求解。
- ERK 显式 Runge-Kutta 积分。
- Gauss-Newton Hessian 近似。
- horizon 默认 `N=20`，`Tf=2.0s`。

stage cost：

```text
y = [x - xref, u, costmap_cost]
```

terminal cost：

```text
y_e = x - xref
```

约束：

- `vx_min <= vx <= vx_max`
- `|vy| <= vy_max`
- `|omega| <= omega_max`
- `|ax| <= ax_max`
- `|ay| <= ay_max`
- `|alpha| <= alpha_max`

### 本项目对 NMPC 的改动

本控制器已经针对四转四驱舵轮和真实定位链路做了多项工程修改：

- 舵轮 native 模式：允许横向跟踪，车头可默认朝目标方向，而不是强制沿路径切线。
- 起步 heading capture：新目标开始时先贴近路径切线，再平滑切到朝终点方向，避免一开始横向偏离全局路径。
- 起步原地对齐状态机：航向误差过大时先原地旋转，并同步刷新 NMPC warm start。
- 终点原地旋转状态机：进入终点 xy 容差后绕过 NMPC，只执行终点 yaw 对齐，减少终点轮组抖动。
- 同目标重规划抑制：当机器人仍贴合旧路径时拒绝突然反向或拉远的新路径，避免狭窄区域来回切换拓扑。
- 局部 A* 避障：若局部路径前方 costmap 代价过高，临时在 costmap 上规划绕行段并拼接回原路径。
- TF jump 检测：ICP 或 map->odom 修正导致状态突变时，重置 warm start。
- LIO 速度输入：优先使用 `/fastlio2/lio_odom` 中与定位源一致的速度作为 NMPC 初始速度。
- VLA replay 模式：按时间序列路径姿态采样参考，适配轨迹重放。

## 局部 A* 避障

局部 A* 是控制器内部的短距离避障补丁，不替代 Nav2 全局规划。

流程：

1. 沿局部路径计算弧长。
2. 在前方 `local_astar_obstacle_lookahead` 范围内查找连续高代价点。
3. 在障碍前选起点，在障碍后超过 `local_astar_reconnect_dist` 且低代价的位置选重连点。
4. 将 map 坐标转换到 costmap 的 odom 坐标。
5. 在 costmap 栅格上做 8 邻域 A*。
6. 路径代价由移动距离和归一化 costmap 代价共同组成。
7. 对 A* 结果做平滑，再拼接回原局部路径。

该修改用于处理全局路径还未重规划、但局部前方已出现障碍的情况。

## `swerve_navigation`

`swerve_navigation` 保存实车导航参数：

- TF 树约定：`map -> odom -> base_link`。
- Nav2 odom 输入：`/odom_safe`。
- 局部 costmap：rolling window，6m x 6m，分辨率 0.05m。
- 障碍输入：`/scan`，由 MID-360/FAST-LIO 点云转换得到。
- 全局 costmap：静态层 + obstacle layer + inflation。
- 全局规划：`nav2_smac_planner/SmacPlanner2D`。
- 控制器插件：`nmpc_controller::NmpcController`。

辅助脚本包括：

- `cmd_vel_safety_gate.py`: 速度命令安全门。
- `safe_odom_mux.py`: 在不同 odom 源之间选择安全输出。
- `livox_to_pointcloud2.py`、`pointcloud_qos_relay.py`、`laser_scan_qos_relay.py`: 消息格式和 QoS 适配。
- `gps_initial_pose.py`、`record_gps_datum.py`: GPS 初始化辅助。
- `vla_path_to_nav2_follow_path.py`、`cmd_vel_replay_conditioner.py`: VLA/轨迹重放辅助。
- `nav_monitor_gui.py`: 导航状态监控。

## `pointcloud_to_laserscan`

Nav2 的 2D costmap 使用 `LaserScan` 更直接。本包把 3D 点云按高度、角度和距离投影成二维扫描：

- 过滤 z 范围外点。
- 按水平角分桶。
- 每个角度保留最近距离。
- 发布 `sensor_msgs/LaserScan`。

本项目使用它把 MID-360/FAST-LIO 点云转换为 `/scan`，使实车导航与仿真调参基线保持一致。

