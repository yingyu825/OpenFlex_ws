## 环境准备

```bash
cd $HOME/openflex_all/openflex_ws
source install/setup.bash
```
# 终端1
## 启动全身运动控制
如果同时需要地图定位和深度图：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=true \
  camera_config:=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```
# 终端2
## 启动 VR 遥操作

VR 遥操作只在录制示教时启动。推理部署时不要启动这个节点；如果它还在运行，先在对应终端 `Ctrl+C` 停止，否则 VR 命令和 policy 输出会同时写控制话题，机器人会出现抖动。

```bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py
```

## 录制数据集

推荐使用本地录制脚本，保证每个 episode 的相对 odom 可以正确归零。现在推荐传入一份共享 schema YAML：follower 用它决定采集哪些 observation 和相机，teleop 用同一份文件决定生成哪些 action。
note:start new epsiode you shoud change openflex_walk_and_grasp_9 \

### schema:chassis_lio_act_vel
```bash
OPENFLEX_KEY_DEBOUNCE_S=2.0 \
OPENFLEX_KEY_MIN_SEGMENT_S=3.0 \
./scripts/lerobot-record-openflex.sh \
  --schema_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --teleop.type=openarmx_leader_ros2 \
  --teleop.ros2.command_timeout_s=0.0 \
  --display_data=true \
  --dataset.num_episodes=150 \
  --dataset.fps=30 \
  --dataset.episode_time_s=70 \
  --dataset.reset_time_s=50 \
  --dataset.single_task="Walk to the table and pick up the cup" \
  --resume=false \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_1
```



### schema: obs_all_act_all
```bash
OPENFLEX_KEY_DEBOUNCE_S=2.0 \
OPENFLEX_KEY_MIN_SEGMENT_S=3.0 \
./scripts/lerobot-record-openflex.sh \
  --schema_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/schemas/obs_all_act_all.yaml \
  --camera_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --teleop.type=openarmx_leader_ros2 \
  --teleop.ros2.command_timeout_s=0.0 \
  --display_data=true \
  --dataset.num_episodes=100 \
  --dataset.fps=15 \
  --dataset.episode_time_s=70 \
  --dataset.reset_time_s=50 \
  --dataset.single_task="Walk to the table and pick up the cup" \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_6
```

录制入口默认不写日志文件，只把输出打印到终端。需要保存日志或用 `tail -F` 监听时，再显式设置：

键盘控制保持 LeRobot 习惯，并增加去抖：

```text
Right arrow  当前 episode/reset 提前结束
Left arrow   放弃并重录当前 episode
Esc          停止录制
```

默认同一个控制键 `2.0s` 内重复触发只算一次，并忽略每个 REC/RST 开始后前 `3.0s` 内的右/左方向键。远程桌面环境可通过 `OPENFLEX_KEY_DEBOUNCE_S` 和 `OPENFLEX_KEY_MIN_SEGMENT_S` 调整。

### 如何查看数据
$HOME/.cache/huggingface/lerobot/YOUR_NAME/openflex_walk_and_grasp_9/

### 继续补充录
在末尾补充指令
```bash
  --resume=true
```


# 终端3(replay 回放)
## 回放

需要更改的是schema_config和--dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_9 \

回放前先关闭 VR 遥操作，并让 Follower 真正发送 action：

```bash
mkdir -p logs

./scripts/lerobot-replay-openflex.sh \
  --schema_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=false \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_9 \
  --dataset.episode=1 2>&1 | tee logs/lerobot_replay_$(date +%Y%m%d_%H%M%S).log
```

使用 `chassis_lio_act_vel.yaml` 时，底盘 action 是 `chassis.kin_vx/kin_vy/kin_wz`，回放会直接发布 `/cmd_vel`，不再需要旧的 `/vla/base_path` 跟踪链路。

# 训练并日志保存
## 上传数据集（filezilla)

## 启动训练
### 远程连接

nvidias-smi
查看GPU占用
### 启动
LeRobot 离线训练默认会把 loss 等训练指标打印到终端。训练时建议用 `tee` 同时保存 stdout/stderr，后续可以直接从日志里查 `loss`。下面是云端 8 卡 ACT 训练成功指令：

```bash
cd $HOME/openflex_all/openflex_ws
mkdir -p logs
set -o pipefail

PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True torchrun --nproc_per_node=8 \
  $(which lerobot-train) \
  --dataset.repo_id=/home/tt_user/lerobot/openflex_walk_and_grasp_9 \
  --policy.type=act \
  --policy.repo_id=local/openflex_walk_and_grasp_9 \
  --policy.push_to_hub=false \
  --output_dir=lerobot/outputs/openflex_walk_and_grasp_9_output \
  --batch_size=4 \
  --policy.use_amp=true \
  --steps=300000 \
  --log_freq=10 \
  --save_freq=5000 2>&1 | tee logs/lerobot_train_$(date +%Y%m%d_%H%M%S).log
```

# 终端3（infer 推理）
## 下载模型文件

## 前置工作
1. 关闭VR节点
2. Rviz2中让头和手臂复位

### 无日志版本
```bash
  ./scripts/lerobot-infer-openflex.py \
    --schema_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
    --camera_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
    --model_path=$HOME/.cache/huggingface/lerobot/YOUR_NAME/openflex_walk_and_grasp_8_output/checkpoints/050000/pretrained_model \
    --dataset_repo_id=YOUR_NAME/eval_openflex_walk_and_grasp_8 \
    --task "Walk to the table and pick up the cup" \
    --fps 15 \
    --episode_time_s 120 \
    --num_episodes 1
```

### 带日志版本
```bash
mkdir -p logs

./scripts/lerobot-infer-openflex.py \
  --schema_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --model_path=$HOME/.cache/huggingface/lerobot/YOUR_NAME/openflex_walk_and_grasp_8_output/checkpoints/020000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_openflex_walk_and_grasp_8 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 120 \
  --num_episodes 1 2>&1 | tee logs/lerobot_infer_$(date +%Y%m%d_%H%M%S).log
```

如果 `--dataset_repo_id` 对应的本地 eval 数据集目录已经存在，推理脚本会自动在 repo 名后追加时间戳，例如 `YOUR_NAME/eval_openflex_walk_and_grasp_8_20260520_153012`，不需要手动删除旧目录。

推理前保持 `wholebody_vla_record.launch.py` 运行，关闭 `wholebody_vr_teleop.launch.py`。如果使用当前推荐 schema，policy 输出的底盘速度会直接发到 `/cmd_vel`。

# 其他
## 已录数据集转换

如果已经录制了大量数据，但训练或推理时只想使用当前 schema 中选定的 observation/action，可以用转换脚本按 schema 重写 LeRobot 数据集：

```bash
cd $HOME/openflex_all/openflex_ws

./scripts/convert_dataset_action_to_future_odom.py \
  --dataset $HOME/.cache/huggingface/lerobot/local/YOUR_DATASET \
  --output-dataset $HOME/.cache/huggingface/lerobot/local/YOUR_DATASET_lio_vel \
  --schema-config chassis_lio_velocity_only_act_vel \
  --overwrite-output
```

先检查转换计划但不写文件：

```bash
./scripts/convert_dataset_action_to_future_odom.py \
  --dataset $HOME/.cache/huggingface/lerobot/local/YOUR_DATASET \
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

## 转换上位机

也可以使用 PyQt5 上位机选择数据集、schema 和输出目录，并通过勾选生成新的 schema：

```bash
cd $HOME/openflex_all/openflex_ws
./scripts/openflex_dataset_converter_gui.py
```

界面中的“检查配置”对应 `--dry-run`，只打印输出维度、字段名和相机开关；“开始转换”会调用同一个转换脚本。界面生成的 schema 默认保存到：

```text
src/openflex_vla/config/schemas/gui_dataset_convert.yaml
```

# 异常情况
## 重启
## 不重启
1. 关闭全身节点
2. 上位软件中，禁用全部CAN->启用全部CAN，多来几次
3. 再次启动全身yunkong节点


