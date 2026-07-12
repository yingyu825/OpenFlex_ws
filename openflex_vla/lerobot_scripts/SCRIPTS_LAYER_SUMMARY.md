# OpenFlex VLA lerobot_scripts 脚本分层与使用手册

本文档是 `/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/lerobot_scripts` 的主说明。该目录是 OpenFlex VLA 的脚本维护位置，服务底盘数据录制、回放、在线推理、数据集处理、定位检查、相机诊断和配置校验。

所有命令默认在工作空间根目录执行：

```bash
cd /home/openarmx/openflex_all/openflex_ws
source install/setup.bash
```

## 一页速查

| 场景 | 推荐命令 | 作用 |
| --- | --- | --- |
| 检查 VLA 底盘配置 | `python3 src/openflex_vla/lerobot_scripts/check_openflex_vla_base_config.py` | 静态校验 follower、leader、FAST-LIVO bridge、控制器和 VLA path bridge 配置。 |
| 查看 FAST-LIO 位姿 | `./src/openflex_vla/lerobot_scripts/check_odom.sh` | 读取 `/fastlio2/lio_odom` 一帧并打印 x/y/z/yaw。 |
| 检查 replay 运行环境 | `./src/openflex_vla/lerobot_scripts/check_vla_replay_system.sh` | 检查 ROS 环境、关键节点、topic、action、TF、数据集和 Python 环境。 |
| 查看 Nav2/VLA 参数 | `./src/openflex_vla/lerobot_scripts/vla_config_manager.sh --info` | 查看普通导航参数和 VLA replay 参数差异。 |
| 启动底盘目标跟踪 | `./src/openflex_vla/lerobot_scripts/start_vla_replay.sh` | 启动 `/vla/base_path` 到底盘速度输出的支持链路。 |
| 录制 LeRobot 数据 | `./src/openflex_vla/lerobot_scripts/lerobot-record-openflex.sh <参数>` | 通过 OpenFlex recorder 写入 LeRobot dataset。 |
| 回放 LeRobot 数据 | `./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh <参数>` | 读取 dataset action 并发送到底盘、头部、升降等执行端。 |
| 在线策略推理 | `python3 src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py --model_path <policy>` | 通过 LeRobot record loop 加载 policy 并部署到 OpenFlex。 |
| 转换底盘 action 标签 | `python3 src/openflex_vla/lerobot_scripts/convert_dataset_action_to_future_odom.py --dataset <path>` | 将 action 的底盘部分改写为未来 odom pose 标签。 |
| 查看 episode 起点 | `python3 src/openflex_vla/lerobot_scripts/show_episode_initial_pose.py <dataset> <episode>` | 打印 episode 初始 odom 和第一帧底盘目标。 |
| 保存录制起点 | `./src/openflex_vla/lerobot_scripts/record_start_pose.sh <dataset_name>` | 将当前 odom 保存为 dataset 起点记录。 |
| 对比起点 | `./src/openflex_vla/lerobot_scripts/compare_pose.sh <dataset_name>` | 对比当前 odom 与保存的 dataset 起点。 |
| 测试压缩图像 | `python3 src/openflex_vla/lerobot_scripts/test_compressed_image.py --topic <topic>` | 解码 `CompressedImage`，统计 FPS、分辨率和错误。 |

## 脚本分层

| 层级 | 脚本 | 推荐保留 | 主要职责 |
| --- | --- | --- | --- |
| 目录说明层 | `SCRIPTS_LAYER_SUMMARY.md` | 是 | 维护脚本目录总入口、分层索引、工作流和单脚本说明。 |
| 配置校验层 | `check_openflex_vla_base_config.py` | 是 | 读取源码配置，验证 VLA 底盘坐标系、odom topic、action mode 和 TF 发布策略。 |
| 配置查看层 | `vla_config_manager.sh` | 是 | 查看 `swerve_navigation` 普通导航配置与 VLA replay 配置的关键差异。 |
| 系统诊断层 | `check_vla_replay_system.sh` | 是 | 检查 replay 前后的 ROS 图、topic、action、TF、dataset 和 Python/LeRobot 环境。 |
| 定位诊断层 | `check_odom.sh` | 是 | 读取 `/fastlio2/lio_odom` 并输出当前位置与姿态角。 |
| 传感器诊断层 | `test_compressed_image.py` | 是 | 订阅并解码压缩图像，确认相机图像流质量。 |
| 数据录制层 | `lerobot-record-openflex.sh` | 是 | 录制入口 wrapper，负责 ROS 环境和本地 recorder 调用。 |
| 数据录制层 | `lerobot_record_openflex.py` | 是 | OpenFlex LeRobot recorder 主实现，控制 episode、reset、frame 写入和信号处理。 |
| 数据回放层 | `start_vla_replay.sh` | 是 | 启动 VLA replay 底盘跟踪链路，接收 `/vla/base_path` 并输出底盘速度命令。 |
| 数据回放层 | `lerobot-replay-openflex.sh` | 是 | 回放入口 wrapper，负责 ROS 环境、OpenFlex Python path 和 replay 默认安全参数。 |
| 策略部署层 | `lerobot-infer-openflex.py` | 是 | 调用 LeRobot policy 推理流程，将 policy 输出映射到 OpenFlex robot action。 |
| 数据集处理层 | `convert_dataset_action_to_future_odom.py` | 是 | 将 LeRobot dataset action 的底盘维度转换为未来 odom pose 标签。 |
| 数据集检查层 | `show_episode_initial_pose.py` | 是 | 查看 episode 初始位姿和首帧底盘目标，辅助判断起点与标签是否一致。 |
| 起点对齐层 | `record_start_pose.sh` | 是 | 记录当前定位起点，用于保证录制、回放和评估起点一致。 |
| 起点对齐层 | `compare_pose.sh` | 是 | 计算当前位姿与记录起点的 x/y/yaw 差异。 |

结论：`scripts` 目录内这些文件都服务于底盘 VLA 数据闭环、运行诊断或数据集处理，建议全部保留。

## 运行前置条件

### ROS 环境

```bash
source /opt/ros/humble/setup.bash
source /home/openarmx/MID_360_nav/Openflex/install/setup.bash
```

必要构建产物：

```text
/home/openarmx/MID_360_nav/Openflex/install/setup.bash
/home/openarmx/MID_360_nav/Openflex/install/swerve_navigation/share/swerve_navigation/launch/vla_replay.launch.py
```

### 核心 topic 和 TF

底盘 VLA 工作流默认使用：

```text
/fastlio2/lio_odom
/vla/base_path
/cmd_vel
odom -> base_link
```

其中 `/fastlio2/lio_odom` 来自 FAST-LIO/FAST-LIVO 定位输出，`/vla/base_path` 来自 LeRobot replay 或在线 policy 输出，`odom -> base_link` 用于底盘目标跟踪闭环。

### LeRobot 环境

默认路径：

```text
/home/openarmx/anaconda3/envs/lerobot/bin/python
/home/openarmx/anaconda3/envs/lerobot/bin/lerobot-record
/home/openarmx/anaconda3/envs/lerobot/bin/lerobot-replay
```

可用环境变量覆盖：

```bash
export LEROBOT_PYTHON=<python>
export LEROBOT_RECORD=<lerobot-record>
export LEROBOT_REPLAY=<lerobot-replay>
```

### 关键源码路径

```text
src/openarmx/openarmx_vla
src/chassis/mapping_localization_layer/fast_livo
src/chassis/navigation_layer/swerve_navigation
src/openarmx_integrated/openarmx_integrated_bringup
```

### Launch 职责

```text
wholebody_vla_record.launch.py
```

启动整机硬件、MID-360、FAST-LIO2 定位和相机。它是录制、回放和在线策略部署共用的整机基础启动入口。

```text
wholebody_vr_teleop.launch.py
```

启动整机 VR 遥控。录制人工示教数据时单独运行；回放和在线策略部署时保持该 launch 不运行。

```text
start_vla_replay.sh
```

启动 VLA 底盘目标跟踪支持链路。回放和在线策略部署时运行，接收 `/vla/base_path` 并驱动底盘闭环跟踪。

## 推荐工作流

### 1. 录制数据

终端 1：启动机器人、传感器、定位和相机。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py
```

默认只发布 RGB 相机图像。需要录制深度图时，终端 1 改为：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py enable_camera_depth:=true
```

如果同时使用地图定位和深度图：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=true \
  camera_config:=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/cameras/cameras_config.yaml \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

相机序列号、topic、分辨率、FPS、QoS 等硬件参数由 `src/openflex_vla/config/cameras/cameras_config.yaml` 管理。schema 只管理数据集相机开关；当前默认 schema 中 `base.enabled: false`，所以 base 相机默认不录入 LeRobot 数据集。

终端 2：启动 VR 遥控输入。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py
```

终端 3：检查配置和定位输出。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
python3 src/openflex_vla/lerobot_scripts/check_openflex_vla_base_config.py
./src/openflex_vla/lerobot_scripts/check_odom.sh
```

终端 4：录制 LeRobot dataset。

```bash
cd /home/openarmx/MID_360_nav/Openflex
./src/openflex_vla/lerobot_scripts/lerobot-record-openflex.sh \
  --schema_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --teleop.type=openarmx_leader_ros2 \
  --dataset.repo_id=local/openflex_base_vla_test \
  --dataset.num_episodes=5 \
  --dataset.fps=15 \
  --dataset.single_task="OpenFlex base VLA recording"
```

录制 depth 时，启动端必须已加 `enable_camera_depth:=true`，录制端 schema 也必须改成带 `depth: true` 的配置，并传入同一份 `--camera_config`，例如：

```bash
--schema_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/schemas/obs_all_act_all.yaml
--camera_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/cameras/cameras_config.yaml
```

### 2. 回放数据

终端 1：启动机器人、定位和相机。保持 `wholebody_vr_teleop.launch.py` 不运行。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py
```

终端 2：启动底盘目标跟踪支持链路。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
./src/openflex_vla/lerobot_scripts/start_vla_replay.sh
```

终端 3：执行 LeRobot replay。

```bash
cd /home/openarmx/MID_360_nav/Openflex
./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh \
  --schema_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --dataset.repo_id=local/openflex_base_vla_test \
  --dataset.episode=0
```

回放前建议执行：

```bash
./src/openflex_vla/lerobot_scripts/check_vla_replay_system.sh
```

### 3. 在线策略推理

终端 1：启动机器人、定位和相机。保持 `wholebody_vr_teleop.launch.py` 不运行。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py
```

终端 2：启动底盘目标跟踪支持链路。

```bash
cd /home/openarmx/MID_360_nav/Openflex
source install/setup.bash
./src/openflex_vla/lerobot_scripts/start_vla_replay.sh
```

终端 3：运行 policy。

```bash
cd /home/openarmx/MID_360_nav/Openflex
python3 src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py \
  --schema_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=/home/openarmx/MID_360_nav/Openflex/src/openflex_vla/config/cameras/cameras_config.yaml \
  --model_path <policy_path_or_repo_id> \
  --dataset_repo_id local/eval_openflex_policy \
  --task "OpenFlex policy deployment"
```

### 4. 数据集标签转换

生成独立输出目录：

```bash
python3 src/openflex_vla/lerobot_scripts/convert_dataset_action_to_future_odom.py \
  --dataset ~/.cache/huggingface/lerobot/local/openflex_base_vla_test \
  --output-dataset ~/.cache/huggingface/lerobot/local/openflex_base_future_odom \
  --horizon 24
```

在输入目录内转换：

```bash
python3 src/openflex_vla/lerobot_scripts/convert_dataset_action_to_future_odom.py \
  --dataset ~/.cache/huggingface/lerobot/local/openflex_base_vla_test \
  --horizon 24
```

在输入目录内转换时，脚本默认备份 `data` 和 `meta`。

## 脚本详情

### `check_openflex_vla_base_config.py`

用途：静态检查 VLA 底盘配置一致性。该脚本不启动 ROS 节点，只读取工作空间内的配置文件。

检查项：

- follower `odom_topic` 为 `/fastlio2/lio_odom`。
- leader `odom_topic` 为 `/fastlio2/lio_odom`。
- follower 使用 episode-relative odom。
- 新版推荐通过 `schema_config` 统一 follower/leader 通道。
- `chassis_lio_act_vel.yaml` 中 observation 使用 `chassis.lio_odom_x/y/theta` 和 `chassis.lio_vx/vy/wz`。
- `chassis_lio_act_vel.yaml` 中 action 使用 `chassis.kin_vx/kin_vy/kin_wz`，来源是 VR `/cmd_vel`，回放时发布到 `/cmd_vel`。
- 未传 `schema_config` 的旧配置仍检查 follower 和 leader 的 `base_action_mode=pose`、`base_path_coordinate_mode=episode_local`。
- `base_path_frame_id` 为 `odom`。
- FAST-LIVO bridge 使用 `world_frame: odom` 和 `body_frame: base_link`。
- FAST-LIVO bridge 发布 `odom -> base_link` TF。
- integrated chassis controller 不重复发布 odom TF。
- VLA path bridge 默认 odom 为 `/fastlio2/lio_odom` 并暴露 `strict_frame_check`。

用法：

```bash
python3 src/openflex_vla/lerobot_scripts/check_openflex_vla_base_config.py
```

通过标准：输出 `OpenFlex VLA base config check passed.` 且返回码为 0。

### `vla_config_manager.sh`

用途：查看 `swerve_navigation` 的普通导航参数和 VLA replay 参数。该脚本只读配置，不直接改配置。

读取文件：

```text
src/chassis/navigation_layer/swerve_navigation/config/nav2_params.yaml
src/chassis/navigation_layer/swerve_navigation/config/nav2_params_vla_replay.yaml
src/chassis/navigation_layer/swerve_navigation/launch/vla_replay.launch.py
```

用法：

```bash
./src/openflex_vla/lerobot_scripts/vla_config_manager.sh --info
./src/openflex_vla/lerobot_scripts/vla_config_manager.sh
```

交互菜单：

- 查看 VLA replay 配置的 `FollowPath` 参数。
- 查看普通导航配置的 `FollowPath` 参数。
- 对比两个 YAML 文件。

### `check_vla_replay_system.sh`

用途：检查 VLA replay 运行环境。适合在 replay 前、policy 部署前或系统异常时执行。

检查项：

- `ROS_DISTRO` 是否存在。
- `vla_replay.launch.py` 是否位于安装空间。
- `robot_state_publisher`、FAST-LIO2、`controller_server`、VLA bridge 节点是否运行。
- `/fastlio2/lio_odom`、`/joint_states`、`/vla/base_path`、`/cmd_vel` 是否存在。
- `/follow_path` action 是否可用。
- `odom -> base_link` TF 是否可查。
- 默认 LeRobot dataset 是否存在。
- Python3 和 `lerobot` Python 包是否可用。

用法：

```bash
./src/openflex_vla/lerobot_scripts/check_vla_replay_system.sh
```

结果解释：

- `PASS` 项表示该依赖已满足。
- `WARN` 项表示该项可能依赖某个尚未启动的运行阶段，需要结合工作流判断。
- `FAIL` 项需要处理后再进行 replay 或 policy 部署。

### `check_odom.sh`

用途：从 `/fastlio2/lio_odom` 读取一帧定位结果并打印位姿。

用法：

```bash
./src/openflex_vla/lerobot_scripts/check_odom.sh
```

输出内容：

- x/y/z 位置。
- yaw 弧度和角度。
- 原始四元数。

适用场景：

- 录制前确认定位稳定。
- 回放前确认 odom topic 有数据。
- 起点对齐前确认机器人当前位姿。

### `test_compressed_image.py`

用途：订阅 ROS 2 `sensor_msgs/CompressedImage`，解码 JPEG 图像，统计图像流状态。该脚本适合单独检查相机链路，也适合在数据录制前确认图像流质量。

用法：

```bash
python3 src/openflex_vla/lerobot_scripts/test_compressed_image.py \
  --topic /cam_left/color/image/compressed \
  --duration 10

python3 src/openflex_vla/lerobot_scripts/test_compressed_image.py \
  --topic /cam_left/color/image/compressed \
  --display
```

输出内容：

- FPS。
- 分辨率。
- 压缩大小。
- 解码错误。

适用场景：

- 录制前检查相机压缩图像是否正常。
- 判断 dataset 录制卡顿是否来自图像流。

### `lerobot-record-openflex.sh`

用途：OpenFlex 数据录制入口 wrapper。

执行内容：

- 检查 LeRobot Python 是否存在。
- 检查工作空间是否已构建。
- source ROS Humble 和工作空间环境。
- 默认不写日志文件；设置 `OPENFLEX_RECORD_LOG_FILE` 时才把 recorder stdout/stderr 写入指定文件。
- 调用 `src/openflex_vla/lerobot_scripts/lerobot_record_openflex.py`。

用法：

```bash
./src/openflex_vla/lerobot_scripts/lerobot-record-openflex.sh <lerobot-record 参数>
```

常用环境变量：

```bash
export LEROBOT_PYTHON=/home/openarmx/anaconda3/envs/lerobot/bin/python
export OPENFLEX_RECORD_LOG_FILE=/home/openarmx/MID_360_nav/Openflex/logs/current_record.log
```

### `lerobot_record_openflex.py`

用途：OpenFlex LeRobot recorder 主实现。它在 LeRobot record loop 基础上适配 OpenFlex 整机和底盘 VLA 数据录制。

关键能力：

- episode 开始时调用 `robot.begin_episode()` 和 `teleop.begin_episode()`。
- reset 阶段调用 `robot.begin_reset()` 和 `teleop.begin_reset()`。
- teleop-only 录制时使用 `teleop.action_features` 作为 dataset action schema。
- 录制阶段显示终端进度。
- reset 阶段不写 dataset frame。
- 支持信号控制。
- 保留 LeRobot 方向键控制，并对控制键做去抖和开头保护，避免远程桌面等输入源连发方向键导致 episode 被连续截断。
- 异常退出时打印完整 traceback，方便从 recorder log 定位原因。

键盘控制：

```text
Right arrow  当前 episode/reset 提前结束
Left arrow   放弃并重录当前 episode
Esc          停止录制
```

键盘去抖环境变量：

```bash
export OPENFLEX_KEY_DEBOUNCE_S=2.0      # 同一个控制键 2 秒内重复触发只算 1 次
export OPENFLEX_KEY_MIN_SEGMENT_S=3.0   # REC/RST 开始后前 3 秒忽略右/左方向键
```

信号控制：

```bash
kill -SIGUSR1 <pid>  # 当前 episode 提前结束并保存
kill -SIGUSR2 <pid>  # 放弃并重录当前 episode
kill -SIGINT  <pid>  # 停止录制
```

推荐入口：通过 `./src/openflex_vla/lerobot_scripts/lerobot-record-openflex.sh` 调用。

### `start_vla_replay.sh`

用途：启动 VLA 底盘 replay/base tracking 支持链路。

默认参数：

```text
base_control_mode=pose_tracker
odom_topic=/fastlio2/lio_odom
vla_path_topic=/vla/base_path
controller_frequency=20.0
pose_target_timeout=2.0
pose_kx=0.7
pose_ky=0.7
pose_k_yaw=0.9
pose_max_wz=0.25
pose_jump_xy=0.15
pose_jump_yaw=0.35
pose_xy_deadband=0.008
pose_yaw_deadband=0.015
pose_target_alpha=0.6
```

用法：

```bash
./src/openflex_vla/lerobot_scripts/start_vla_replay.sh
```

常用参数：

```bash
./src/openflex_vla/lerobot_scripts/start_vla_replay.sh \
  --controller-frequency 20.0 \
  --odom-topic /fastlio2/lio_odom \
  --vla-path-topic /vla/base_path \
  --base-control-mode pose_tracker \
  --pose-target-timeout 2.0 \
  --pose-kx 0.7 \
  --pose-ky 0.7 \
  --pose-k-yaw 0.9 \
  --pose-max-wz 0.25 \
  --pose-jump-xy 0.15 \
  --pose-jump-yaw 0.35 \
  --pose-xy-deadband 0.008 \
  --pose-yaw-deadband 0.015 \
  --pose-target-alpha 0.6
```

底层调用：

```bash
ros2 launch swerve_navigation vla_replay.launch.py ...
```

### `lerobot-replay-openflex.sh`

用途：OpenFlex 数据回放入口 wrapper。

执行内容：

- source ROS Humble 和工作空间环境。
- 设置 OpenFlex VLA 相关 `PYTHONPATH`。
- 设置 replay 期间的相机等待策略。
- 调用 `lerobot-replay`。

默认行为：

- 自动设置 `--robot.skip_send_action=false`。
- 自动设置 `--robot.base_replay_gate_non_base_until_base_reached=true`。
- replay 时禁用不需要等待的相机，避免动作循环被相机超时阻塞。

用法：

```bash
./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh <lerobot-replay 参数>
```

常用环境变量：

```bash
export LEROBOT_REPLAY=/home/openarmx/anaconda3/envs/lerobot/bin/lerobot-replay
export OPENFLEX_DISABLED_CAMERAS=head,right_wrist,left_wrist,base
export OPENFLEX_CAMERA_WARMUP=0
export OPENFLEX_REPLAY_DRY_RUN=1
export OPENFLEX_REPLAY_GATE_BASE_FIRST=0
```

### `lerobot-infer-openflex.py`

用途：在线策略推理入口。该脚本调用 LeRobot record loop 加载 policy，并把 policy 输出映射为 OpenFlex robot action。

用法：

```bash
python3 src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py \
  --model_path <policy_path_or_repo_id> \
  --dataset_repo_id local/eval_openflex_policy \
  --task "OpenFlex policy deployment" \
  --fps 15 \
  --episode_time_s 120 \
  --num_episodes 1
```

常用参数：

- `--odom_topic`: 默认 `/fastlio2/lio_odom`。
- `--enable_base` / `--no-enable_base`
- `--enable_head` / `--no-enable_head`
- `--enable_lift` / `--no-enable_lift`
- `--push_to_hub` / `--no-push_to_hub`

额外 LeRobot 参数可放在 `--` 后传入：

```bash
python3 src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py \
  --model_path <policy_path_or_repo_id> \
  -- --policy.device=cuda
```

### `convert_dataset_action_to_future_odom.py`

用途：将 LeRobot dataset action 改写为 future odom pose 标签。

转换规则：

- action 前 `arm_head_dims` 维保持不变，默认 18 维。
- 底盘 action 后缀替换为 `base_target_x`、`base_target_y`、`base_target_theta`。
- 目标来自同一 episode 内未来 `horizon` 帧的 `observation.state.odom_x/y/theta`。
- episode 尾部不足 `horizon` 帧时，目标钳制到该 episode 最后一帧。
- `base_target_theta` 归一化到 `[-pi, pi]`。
- 同步更新 parquet 数据、`meta/info.json`、全局 stats 和 episode stats。

用法：

```bash
python3 src/openflex_vla/lerobot_scripts/convert_dataset_action_to_future_odom.py \
  --dataset ~/.cache/huggingface/lerobot/local/openflex_base_vla_test \
  --output-dataset ~/.cache/huggingface/lerobot/local/openflex_base_future_odom \
  --horizon 24
```

常用参数：

- `--output-dataset`: 输出到新 dataset 目录。
- `--horizon`: 未来帧偏移，默认 24。
- `--arm-head-dims`: 保留的非底盘 action 维度，默认 18。
- `--no-backup`: 在输入目录内转换时不生成备份。
- `--overwrite-output`: 允许覆盖已有输出目录。

安全建议：优先使用 `--output-dataset` 生成新目录；需要在输入目录内转换时，保留默认备份行为。

### `show_episode_initial_pose.py`

用途：读取 dataset 并显示指定 episode 的第一帧位姿和底盘目标。

用法：

```bash
python3 src/openflex_vla/lerobot_scripts/show_episode_initial_pose.py \
  ~/.cache/huggingface/lerobot/local/openflex_base_vla_test \
  0
```

输出内容：

- episode 总帧数。
- 录制开始时的 odom x/y/theta。
- 第一帧底盘目标 x/y/theta。
- 第一帧目标相对初始 odom 的位移。

依赖：

```bash
pip install pandas pyarrow numpy
```

### `record_start_pose.sh`

用途：保存当前 `/fastlio2/lio_odom` 为指定 dataset 的起点记录。

用法：

```bash
./src/openflex_vla/lerobot_scripts/record_start_pose.sh openflex_base_vla_test
```

输出文件：

```text
start_poses/openflex_base_vla_test_start_pose.txt
```

适用场景：

- 开始录制前记录机器人摆放位置。
- 回放或评估前建立起点对齐参考。

### `compare_pose.sh`

用途：对比当前 odom 与 `record_start_pose.sh` 保存的起点记录。

用法：

```bash
./src/openflex_vla/lerobot_scripts/compare_pose.sh openflex_base_vla_test
```

判断阈值：

- 小于 0.05 m 且小于 0.09 rad：对齐良好。
- 小于 0.20 m 且小于 0.35 rad：可接受。
- 超出阈值：调整机器人起点或重新初始化定位。

## 常见排障入口

| 现象 | 优先执行 | 重点看 |
| --- | --- | --- |
| replay 不动或底盘不跟随 | `./src/openflex_vla/lerobot_scripts/check_vla_replay_system.sh` | `/vla/base_path`、`/cmd_vel`、`controller_server`、TF。 |
| 定位跳变或无定位 | `./src/openflex_vla/lerobot_scripts/check_odom.sh` | `/fastlio2/lio_odom` 是否有数据，yaw 是否稳定。 |
| VLA path frame 不一致 | `python3 src/openflex_vla/lerobot_scripts/check_openflex_vla_base_config.py` | `base_path_frame_id`、`episode_local`、`strict_frame_check`。 |
| 回放时动作循环被相机阻塞 | `./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh ...` | `OPENFLEX_DISABLED_CAMERAS` 和 `OPENFLEX_CAMERA_WARMUP`。 |
| 录制数据标签不适合训练 future pose | `convert_dataset_action_to_future_odom.py` | `horizon`、`arm_head_dims`、输出 dataset 路径。 |
| episode 起点对不上 | `record_start_pose.sh` + `compare_pose.sh` | x/y/yaw 差异和机器人摆放位置。 |
| 相机压缩图像异常 | `test_compressed_image.py` | FPS、分辨率、解码错误。 |

## 安全使用规则

1. 真机 replay 或 policy 部署前，先确认急停、遥控接管和安全区域可用。
2. 录制人工示教数据时，`wholebody_vr_teleop.launch.py` 单独运行；录制结束后只停止这个 VR 遥控终端。
3. replay 和 policy 部署前，保持 `wholebody_vr_teleop.launch.py` 不运行。
4. replay 前先启动机器人定位，再启动 `start_vla_replay.sh`，最后启动 `lerobot-replay-openflex.sh`。
5. 在线 policy 推理前，先使用低速、短 episode 和可接管环境验证。
6. 数据集转换优先输出到新目录；需要覆盖输出目录时显式使用 `--overwrite-output`。
7. 在输入目录内转换 dataset 时，保留默认备份，确认无误后再清理备份。
8. 环境变量只在当前终端生效；需要复现实验时，把关键变量写入运行记录。

## 维护规则

1. 新增脚本时，在“脚本分层”和“脚本详情”中同时登记。
2. 工作空间级脚本保留在 `scripts`；单个 ROS 包专用脚本放到对应包的 `scripts` 目录。
3. 脚本内涉及 `src/chassis` 的路径时，使用当前分层目录：
   - `src/chassis/base_model_interface_layer`
   - `src/chassis/hardware_sensor_layer`
   - `src/chassis/motion_control_layer`
   - `src/chassis/mapping_localization_layer`
   - `src/chassis/navigation_layer`
   - `src/chassis/system_bringup_layer`
   - `src/chassis/tools_common_layer`
   - `src/chassis/simulation_layer`
4. 需要调用 ROS 包资源时，优先通过安装空间、`ros2 launch`、`get_package_share_directory` 或包名解析，不硬编码源码包路径。
5. 会改写 dataset 的脚本必须提供输出目录选项或自动备份机制。
6. 说明文档必须和脚本实际参数、默认 topic、默认路径保持一致。
