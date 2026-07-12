# 仿真对接层

当前底盘工程内只保留仿真对接层目录，不直接放入旧仿真包。旧 Gazebo 工程位于：

```text
/home/openarmx/MID_360_nav/4D_4W_gazebo/src/swerve_gazebo
```

该旧工程可作为仿真资源和启动参考，但驱动轮已经在当前项目中替换，驱动算法也已经以当前项目为准。因此仿真对接时应复用当前项目的模型、控制器参数和驱动约束，不应把旧仿真包里的旧驱动假设反向合入实车工程。

## 外部仿真工程内容

- `launch`: Gazebo 房间、建图、导航调参启动。
- `config`: Gazebo controller 和 LIO 仿真配置。
- `models`, `worlds`, `xacro`: 仿真模型、世界和 Gazebo 控制描述。
- `scripts`: 等待 TF、等待 clock、导出 SDF、控制器检查等辅助脚本。

## 本层职责

本层记录仿真与当前底盘工程的边界和同步原则。若未来需要把仿真重新纳入本工程，应在本层放置新的仿真包，并以当前项目的 `swerve_description`、`swerve_controller`、`nmpc_controller` 和 Nav2 参数为基准。

