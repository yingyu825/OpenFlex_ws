# OpenFlex VLA

本目录是 OpenFlex 全身 VLA 数据采集、VR 示教标签、LeRobot 接入与策略回放相关代码。

VLA 建议学习短程移动操作：底盘到位微调、升降台、头部观察和双臂操作。长距离移动、避障和全局路径规划应交给导航系统。

## 目录说明

| 包 | 作用 |
| --- | --- |
| `openarmx_lerobot` | 全身采集、相机、VR 遥操作 launch |
| `lerobot_robot_openflex_follower_ros2` | LeRobot Robot/Follower 到 OpenFlex ROS 2 话题的桥接 |
| `lerobot_teleoperator_openflex_leader_ros2` | LeRobot Teleoperator/Leader 到 VR 示教数据的桥接 |

## 环境准备

```bash
cd /home/openarmx/openflex_all/openflex_ws
source install/setup.bash
```

## 启动全身采集系统

默认采集启动：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py
```

该命令会启动整机硬件、Livox MID-360、FAST-LIO2 里程计和四路相机。VR 遥操作建议单独启动，便于录制结束或 replay 前独立关闭。

默认启动只发布 RGB，不发布深度图。如果需要录制相机深度，启动时必须额外加 `enable_camera_depth:=true`，并在录制时使用带 `depth: true` 的 schema，例如 `obs_all_act_all.yaml`。

相机硬件参数独立放在：

```text
src/openflex_vla/config/cameras/cameras_config.yaml
```

该文件管理 RealSense 序列号、ROS topic、图像尺寸、FPS、QoS、深度可视化范围等。`wholebody_vla_record.launch.py` 默认读取这个文件；如果换相机或改 topic，可以传入自定义配置：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  camera_config:=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml
```

如果希望采集时同时使用已有地图定位，需要同时传入三个地图参数。当前工作空间已有地图的默认目录结构是：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

如果同时需要地图定位和深度图：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=true \
  camera_config:=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

`pcd_path`、`map_yaml`、`initial_pose` 三者都为空时，不启动地图定位；三者都传入时，会额外启动 `map_server` 和 ICP 定位，并发布 `map -> odom` TF。

如果使用命名地图目录，启动前先确认 3D 和 2D 地图文件都存在：

```bash
export MAP_NAME=your_map
test -f "$HOME/openflex_all/openflex_maps/3d/$MAP_NAME/map.pcd"
test -f "$HOME/openflex_all/openflex_maps/2d/$MAP_NAME/map.yaml"
```

确认存在后再使用命名路径启动：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/$MAP_NAME/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/$MAP_NAME/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

## 启动 VR 遥操作

VR 遥操作只在录制示教时启动。推理部署时不要启动这个节点；如果它还在运行，先在对应终端 `Ctrl+C` 停止，否则 VR 命令和 policy 输出会同时写控制话题，机器人会出现抖动。

```bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py
```

录制底盘数据时建议降低速度：

```bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py \
  vr_max_linear_speed:=0.2 \
  vr_boost_linear_speed:=0.35 \
  vr_max_angular_speed:=0.5 \
  vr_linear_expo:=2.0 \
  vr_angular_expo:=2.5
```

## 录制前检查

```bash
ros2 topic hz /joint_states
ros2 topic hz /fastlio2/lio_odom
ros2 topic hz /cam_left/color/image/compressed
ros2 topic hz /cam_right/color/image/compressed
ros2 topic hz /cam_head/color/image/compressed
ros2 topic hz /cam_base/color/image/compressed
```

只有使用 `enable_camera_depth:=true` 启动后，才检查 depth：

```bash
ros2 topic list | grep depth
ros2 topic hz /cam_left/depth/image
ros2 topic hz /cam_right/depth/image
ros2 topic hz /cam_head/depth/image
ros2 topic hz /cam_base/depth/image
```

RViz2 默认配置里有 `Cameras` 和 `DepthCameras` 两个分组。`DepthCameras` 下的四路深度图默认不勾选；使用 `enable_camera_depth:=true` 启动并确认 `/cam_*/depth/image` 有数据后，在 RViz2 左侧勾选 `DepthCameras` 下对应的 `LeftWristDepth`、`RightWristDepth`、`HeadDepth` 或 `BaseDepth`。

如果启用了地图定位：

```bash
ros2 run tf2_ros tf2_echo map odom
```

## 录制数据集

推荐使用本地录制脚本，保证每个 episode 的相对 odom 可以正确归零。现在推荐传入一份共享 schema YAML：follower 用它决定采集哪些 observation 和相机，teleop 用同一份文件决定生成哪些 action。

```bash
OPENFLEX_KEY_DEBOUNCE_S=2.0 \
OPENFLEX_KEY_MIN_SEGMENT_S=3.0 \
./scripts/lerobot-record-openflex.sh \
  --schema_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/schemas/obs_all_act_all.yaml \
  --camera_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --teleop.type=openarmx_leader_ros2 \
  --teleop.ros2.command_timeout_s=0.0 \
  --display_data=true \
  --dataset.num_episodes=50 \
  --dataset.fps=15 \
  --dataset.episode_time_s=70 \
  --dataset.reset_time_s=50 \
  --dataset.single_task="Walk to the table and pick up the cup" \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_3
```

注意：
1. 继续录制加 `--resume=true`，其他参数不变。
2. 中断后重新录制时，请更改 `repo_id` 或删除 `repo_id` 对应的数据集目录。

录制时保持 `--robot.skip_send_action=true`，因为真实运动由 VR 遥操作节点控制。

录制入口默认不写日志文件，只把 stdout/stderr 打印到终端。如果需要边录边定位问题，推荐显式设置固定日志：

```bash
export OPENFLEX_RECORD_LOG_FILE=/home/openarmx/openflex_all/openflex_ws/logs/current_record.log
```

键盘控制保持 LeRobot 习惯，并增加 OpenFlex 去抖：

```text
Right arrow  当前 episode/reset 提前结束
Left arrow   放弃并重录当前 episode
Esc          停止录制
```

默认同一个控制键 `2.0s` 内重复触发只算一次，并忽略每个 REC/RST 开始后前 `3.0s` 内的右/左方向键。远程桌面录制时可调大：

```bash
export OPENFLEX_KEY_DEBOUNCE_S=2.0
export OPENFLEX_KEY_MIN_SEGMENT_S=3.0
```

也可以使用信号控制，信号不受键盘最短段时间限制：

```bash
kill -SIGUSR1 <pid>  # 当前 episode 提前结束并保存
kill -SIGUSR2 <pid>  # 放弃并重录当前 episode
kill -SIGINT  <pid>  # 停止录制
```

### Schema 配置

共享 schema 文件放在：

```text
src/openflex_vla/config/schemas/
```

schema 只管理数据集通道开关，例如 observation/action、相机是否启用、是否采集 RGB/depth。相机硬件参数不要写在 schema 里，统一写到 `src/openflex_vla/config/cameras/cameras_config.yaml`。

当前预设：

| 文件 | 作用 |
| --- | --- |
| `chassis_lio_act_vel.yaml` | 推荐默认配置。采集 episode-local LIO 位姿、LIO twist、双臂、头、升降、右腕/左腕/头部 RGB 图像。底盘 action 是 `/cmd_vel` 速度。 |
| `chassis_lio_velocity_only_act_vel.yaml` | 窄底盘速度配置。底盘 observation 只保留 `chassis.lio_vx/vy/wz`，IMU 和升降台标量关闭，底盘 action 是 `/cmd_vel` 速度。适合把旧数据集转换成推理端只需要 LIO 速度的格式。 |
| `obs_all_act_all_rgb_only.yaml` | 全量 observation/action，但相机只采集 RGB，不采集 depth。适合当前默认 `wholebody_vla_record.launch.py`，不会等待 `/cam_*/depth/image`。 |
| `obs_all_act_all.yaml` | 全量采集配置。额外打开地图位姿、轮式/FK odom twist、IMU 和相机深度图。 |

使用 `chassis_lio_act_vel.yaml` 时，底盘通道是：

| 类型 | 字段名 | 来源 |
| --- | --- | --- |
| Observation | `chassis.lio_odom_x/y/theta` | `/fastlio2/lio_odom` 位姿，`begin_episode()` 时把当前位置作为 episode-local 零点 |
| Observation | `chassis.lio_vx/vy/wz` | `/fastlio2/lio_odom` twist |
| Action | `chassis.kin_vx/kin_vy/kin_wz` | VR 节点发出的 `/cmd_vel`，回放时再发布到 `/cmd_vel` |

相机配置中 `enabled` 是总开关，`rgb` / `depth` 是子开关。如果 `enabled: false`，即使 `rgb: true` 或 `depth: true`，该相机也不会采集任何图像。

相机的 `serial_no`、`rgb_topic`、`depth_topic`、`width`、`height`、`fps`、`qos_reliability` 等字段都在 `cameras_config.yaml` 中维护。schema 中不要再写这些硬件字段。

当前预设中 `base` 相机的硬件配置仍保留在 `cameras_config.yaml`，但 schema 里的 `base.enabled` 默认是 `false`，所以 LeRobot 数据集默认不录入 base 相机。需要录入时只改 schema 中的 `base.enabled: true`。

当前深度图默认使用原始 `sensor_msgs/Image` 话题，例如 `/cam_head/depth/image`。如需使用压缩深度图，不要把 `depth_topic` 直接改成 `/compressed`；应在 `cameras_config.yaml` 中保持 `depth_topic` 为 raw topic，同时设置 `depth_use_compressed: true`，录制端会订阅对应的 `depth_compressed_topic`，例如 `/cam_left/depth/image/compressedDepth`。

默认一键启动不会发布 depth，目的是降低 4 路 RealSense 同时采集时的 USB、DDS 和 Rerun 显示压力。如果使用 `obs_all_act_all.yaml` 这类 `depth: true` 的 schema，必须启动相机深度：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=true \
  camera_config:=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

录制 depth 要同时满足三个条件：启动系统时加 `enable_camera_depth:=true`，录制脚本使用 `obs_all_act_all.yaml` 或其他相机 `depth: true` 的 schema，并且录制脚本传入同一份 `--camera_config`。只满足其中一部分都不会在 LeRobot observation 中得到正确深度图。

如果只需要全量状态和动作，但不需要 depth，录制命令改用：

```bash
--schema_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/schemas/obs_all_act_all_rgb_only.yaml
```

`lerobot_robot_openflex_follower_ros2/config.py` 仍然在使用，不能删除。它提供 follower 的 dataclass、ROS 2 默认值和无 YAML 时的兜底相机配置。正常录制时，`--schema_config` 只决定相机开关，`--camera_config` 决定序列号、topic、尺寸、FPS、QoS 和深度显示范围。

## 训练日志保存

LeRobot 离线训练默认会把 loss、学习率和耗时等指标打印到终端。训练时建议用 `tee` 同时保存 stdout/stderr，便于训练结束后回看 loss 曲线或排查中断原因。下面是云端 8 卡 ACT 训练成功指令：

```bash
cd /home/openarmx/openflex_all/openflex_ws
mkdir -p logs
set -o pipefail

PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True torchrun --nproc_per_node=8 \
  $(which lerobot-train) \
  --dataset.repo_id=/home/tt_user/lerobot/openflex_walk_and_grasp_8 \
  --policy.type=act \
  --policy.repo_id=local/openflex_walk_and_grasp_8 \
  --policy.push_to_hub=false \
  --output_dir=lerobot/outputs/openflex_walk_and_grasp_8_output \
  --batch_size=4 \
  --policy.use_amp=true \
  --steps=300000 \
  --log_freq=10 \
  --save_freq=5000 2>&1 | tee logs/lerobot_train_$(date +%Y%m%d_%H%M%S).log
```

这里必须写 `2>&1`，表示把 stderr 合并到 stdout；不要写成 `2>1`，后者会把错误输出写到名为 `1` 的文件。

继续训练并希望写入同一个日志文件时，用 `tee -a` 追加：

```bash
PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True torchrun --nproc_per_node=8 \
  $(which lerobot-train) \
  --dataset.repo_id=/home/tt_user/lerobot/openflex_walk_and_grasp_8 \
  --policy.type=act \
  --policy.repo_id=local/openflex_walk_and_grasp_8 \
  --policy.push_to_hub=false \
  --output_dir=lerobot/outputs/openflex_walk_and_grasp_8_output \
  --batch_size=4 \
  --policy.use_amp=true \
  --steps=300000 \
  --log_freq=10 \
  --save_freq=5000 2>&1 | tee -a logs/current_train.log
```

## 已录数据集转换

如果已经录制了大量数据，但训练或推理时只想使用当前 schema 中选定的 observation/action，可以用转换脚本按 schema 重写 LeRobot 数据集：

```bash
cd /home/openarmx/openflex_all/openflex_ws

./scripts/convert_dataset_action_to_future_odom.py \
  --dataset /home/openarmx/.cache/huggingface/lerobot/local/YOUR_DATASET \
  --output-dataset /home/openarmx/.cache/huggingface/lerobot/local/YOUR_DATASET_lio_vel \
  --schema-config chassis_lio_velocity_only_act_vel \
  --overwrite-output
```

先检查转换计划但不写文件：

```bash
./scripts/convert_dataset_action_to_future_odom.py \
  --dataset /home/openarmx/.cache/huggingface/lerobot/local/YOUR_DATASET \
  --schema-config chassis_lio_velocity_only_act_vel \
  --dry-run
```

`--schema-config` 可以传 `src/openflex_vla/config/schemas/` 下的文件名、文件 stem，或完整路径。传入 schema 后，脚本会同步更新：

```text
data/*/*.parquet
meta/info.json
meta/stats.json
meta/episodes/*/*.parquet
```

字段映射规则：

| 目标字段 | 旧数据集兼容来源 |
| --- | --- |
| `chassis.lio_vx/vy/wz` | `x.vel/y.vel/theta.vel` |
| `chassis.kin_vx/vy/wz` | 优先使用旧 action 的 `x.vel/y.vel/theta.vel` 或 `base_vx/base_vy/base_wz` |
| `chassis.kin_vx/vy/wz` | 如果旧 action 是 `base_target_*` 或 `base_path_*`，脚本会按 `--base-trajectory-dt` 从未来位姿/路径反推近似速度 |

如果旧数据集缺少某些新 schema 要求的标量字段，脚本默认报错。确认可以用 0.0 补齐时再加：

```bash
--allow-missing
```

不传 `--schema-config` 时，脚本保持旧功能：保留前 `--arm-head-dims` 个 action，并把底盘 action 改成未来 `base_target_x/y/theta`。

### 转换上位机

也可以使用 PyQt5 上位机选择数据集、schema 和输出目录，并通过勾选生成新的 schema：

```bash
cd /home/openarmx/openflex_all/openflex_ws
./scripts/openflex_dataset_converter_gui.py
```

界面中的“检查配置”对应 `--dry-run`，只打印输出维度、字段名和相机开关；“开始转换”会调用同一个转换脚本。界面生成的 schema 默认保存到：

```text
src/openflex_vla/config/schemas/gui_dataset_convert.yaml
```

## 回放

回放前先关闭 VR 遥操作，并让 Follower 真正发送 action：

```bash
mkdir -p logs

./scripts/lerobot-replay-openflex.sh \
  --schema_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=false \
  --dataset.repo_id=local/openflex_base_vla_test \
  --dataset.episode=0 2>&1 | tee logs/lerobot_replay_$(date +%Y%m%d_%H%M%S).log
```

使用 `chassis_lio_act_vel.yaml` 时，底盘 action 是 `chassis.kin_vx/kin_vy/kin_wz`，回放会直接发布 `/cmd_vel`，不再需要旧的 `/vla/base_path` 跟踪链路。

## 推理部署

在线推理建议单独写清楚，因为它不是 replay 已录好的 action，而是实时读取 observation、调用 policy、再把 policy 输出发给机器人。

推理启动时只保持 `wholebody_vla_record.launch.py` 这类硬件/感知节点运行，不要启动 `wholebody_vr_teleop.launch.py`。如果 VR 遥操作节点正在运行，先停止它，否则 VR 命令和 policy 输出会同时写 `/cmd_vel` 等控制话题，机器人推理时会明显抖动。

```bash
mkdir -p logs

./scripts/lerobot-infer-openflex.py \
  --schema_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --model_path=/home/openarmx/.cache/huggingface/lerobot/YOUR_NAME/openflex_walk_and_grasp_8_output/checkpoints/020000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_openflex_walk_and_grasp_8 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 120 \
  --num_episodes 1 2>&1 | tee logs/lerobot_infer_$(date +%Y%m%d_%H%M%S).log
```

如果 `--dataset_repo_id` 对应的本地 eval 数据集目录已经存在，推理脚本会自动在 repo 名后追加时间戳，例如 `YOUR_NAME/eval_openflex_walk_and_grasp_8_20260520_153012`，不需要手动删除旧目录。

推理前保持 `wholebody_vla_record.launch.py` 运行，关闭 `wholebody_vr_teleop.launch.py`。如果使用当前推荐 schema，policy 输出的底盘速度会直接发到 `/cmd_vel`。
