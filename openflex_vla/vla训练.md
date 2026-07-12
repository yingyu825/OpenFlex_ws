# OpenFlex VLA 训练教程

本文档是 OpenFlex VLA 数据采集、回放、数据转换和云端训练的当前推荐流程。推理部署请看同目录的 `vla推理.md`。

## 1. 本地路径和推荐配置

所有本地采集、回放命令都从 Openflex 工作区根目录执行。**每开一个新终端，都先执行这一段**：

```bash
cd $HOME/openflex_all/openflex_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export OPENFLEX_VLA_DIR=$HOME/openflex_all/openflex_ws/src/openflex_vla
export OPENFLEX_SCHEMA=$OPENFLEX_VLA_DIR/config/schemas/chassis_lio_act_vel.yaml
export OPENFLEX_CAMERA_CONFIG=$HOME/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config_30fps.yaml
```

当前默认推荐使用 `chassis_lio_act_vel.yaml`：

- observation：FAST-LIO episode-local 位姿、FAST-LIO 速度、双臂、头部、升降、三路 RGB 相机。
- action：底盘速度 `chassis.kin_vx/kin_vy/kin_wz`、双臂、头部、升降。
- 底盘 action 会直接发布到 `/cmd_vel`，不再走旧的 `/vla/base_path` 跟踪链路。

## 2. 启动机器人和相机

终端 1 启动全身系统。普通采集使用下面命令：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=false \
  camera_config:=$OPENFLEX_CAMERA_CONFIG
```

如果采集时需要已有地图定位，同时传入三项地图参数：

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=false \
  camera_config:=$OPENFLEX_CAMERA_CONFIG \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

如果使用 `obs_all_act_all.yaml` 这类包含深度图的 schema，把 `enable_camera_depth:=false` 改成 `true`。

## 3. 启动 VR 示教

终端 2 启动 VR 遥操作。它只在录制示教时运行：

```bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py
```

回放和推理前必须关闭 VR 终端，否则 VR 命令和 policy 输出会同时写控制话题，机器人会抖动。

## 4. 录制数据集

终端 3 录制数据集。新数据集需要更换 `--dataset.repo_id`，不要覆盖旧数据：

```bash
OPENFLEX_KEY_DEBOUNCE_S=2.0 \
OPENFLEX_KEY_MIN_SEGMENT_S=3.0 \
./src/openflex_vla/lerobot_scripts/lerobot-record-openflex.sh \
  --schema_config=$OPENFLEX_SCHEMA \
  --camera_config=$OPENFLEX_CAMERA_CONFIG \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --teleop.type=openarmx_leader_ros2 \
  --teleop.ros2.command_timeout_s=0.0 \
  --display_data=true \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_001 \
  --dataset.num_episodes=150 \
  --dataset.fps=15 \
  --dataset.episode_time_s=70 \
  --dataset.reset_time_s=50 \
  --dataset.single_task="Walk to the table and pick up the cup" \
  --resume=false
```

数据默认保存在：

```text
$HOME/.cache/huggingface/lerobot/YOUR_NAME/openflex_walk_and_grasp_001/
```

键盘控制：

```text
Right arrow  当前 episode/reset 提前结束并保存
Left arrow   放弃并重录当前 episode
Esc          停止录制
```

远程桌面容易重复触发方向键，默认同一个控制键 `2.0s` 内重复触发只算一次，并忽略每个 REC/RST 开始后前 `3.0s` 的方向键。需要时调整 `OPENFLEX_KEY_DEBOUNCE_S` 和 `OPENFLEX_KEY_MIN_SEGMENT_S`。

继续补录同一个数据集时，保持 `repo_id`、`fps`、`schema_config` 不变，只改：

```bash
  --resume=true
```

## 5. 回放检查

回放前关闭 VR 终端，保持 `wholebody_vla_record.launch.py` 运行。回放脚本会默认让 follower 发送 action：

```bash
mkdir -p logs

./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh \
  --schema_config=$OPENFLEX_SCHEMA \
  --camera_config=$OPENFLEX_CAMERA_CONFIG \
  --robot.type=openarmx_follower_ros2 \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_001 \
  --dataset.episode=0 \
  2>&1 | tee logs/lerobot_replay_$(date +%Y%m%d_%H%M%S).log
```

如果只想检查数据和控制链路但不让机器人动，设置：

```bash
OPENFLEX_REPLAY_DRY_RUN=1 ./src/openflex_vla/lerobot_scripts/lerobot-replay-openflex.sh \
  --schema_config=$OPENFLEX_SCHEMA \
  --camera_config=$OPENFLEX_CAMERA_CONFIG \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp_001 \
  --dataset.episode=0
```

## 6. 旧数据集转换

已有旧数据集需要按当前 schema 重写 observation/action 时，先 dry-run：

```bash
cd $HOME/openflex_all/openflex_ws

./src/openflex_vla/lerobot_scripts/convert_dataset_action_to_future_odom.py \
  --dataset $HOME/.cache/huggingface/lerobot/YOUR_NAME/OLD_DATASET \
  --schema-config chassis_lio_act_vel \
  --dry-run
```

确认无误后写入新数据集：

```bash
./src/openflex_vla/lerobot_scripts/convert_dataset_action_to_future_odom.py \
  --dataset $HOME/.cache/huggingface/lerobot/YOUR_NAME/OLD_DATASET \
  --output-dataset $HOME/.cache/huggingface/lerobot/YOUR_NAME/OLD_DATASET_chassis_lio_act_vel \
  --schema-config chassis_lio_act_vel \
  --overwrite-output
```

如果旧数据缺少当前 schema 要求的标量字段，脚本会报错。确认可以用 `0.0` 补齐时再加 `--allow-missing`。

也可以用图形界面转换：

```bash
cd $HOME/openflex_all/openflex_ws
./src/openflex_vla/lerobot_scripts/openflex_dataset_converter_gui.py
```

## 7. 上传数据到训练服务器

服务器侧训练命令假设数据集位于：

```text
/home/tt_user/data/lerobot/DATASET_NAME/
```

例如本地数据集 `YOUR_NAME/openflex_walk_and_grasp_001` 上传后，服务器目录建议命名为：

```text
/home/tt_user/data/lerobot/openflex_walk_and_grasp_001/
```

可用 FileZilla 上传，也可用 `rsync`：

```bash
rsync -av \
  -e "ssh -i $HOME/下载/id_rsa_2048_206 -p 14187" \
  "$HOME/.cache/huggingface/lerobot/YOUR_NAME/openflex_walk_and_grasp_001/" \
  tt_user@221.238.217.216:/home/tt_user/data/lerobot/openflex_walk_and_grasp_001/
```

## 8. 进入训练服务器

```bash
ssh -i "$HOME/下载/id_rsa_2048_206" -p 14187 tt_user@221.238.217.216
watch -n1 nvidia-smi
```

常用环境：

```bash
source ~/miniforge3/bin/activate lerobot-act
source ~/miniforge3/bin/activate lerobot-pi0
source ~/miniforge3/bin/activate lerobot-xvla
source ~/miniforge3/bin/activate lerobot-pi0.5
conda deactivate
```

每次训练前先设置数据集变量。`DATASET_NAME` 必须同时匹配 `--dataset.repo_id` 和 `--dataset.root` 的目录名：

```bash
export DATASET_NAME=openflex_walk_and_grasp_001
export DATASET_ROOT=/home/tt_user/data/lerobot/$DATASET_NAME
export OUTPUT_ROOT=/home/tt_user/data/outputs

export HF_HUB_OFFLINE=1
export TRANSFORMERS_OFFLINE=1
export HF_DATASETS_OFFLINE=1
export HF_HUB_DISABLE_TELEMETRY=1
```

## 9. ACT 训练

```bash
source ~/miniforge3/bin/activate lerobot-act

torchrun --nproc_per_node=1 \
  $(which lerobot-train) \
  --dataset.repo_id=$DATASET_NAME \
  --dataset.root=$DATASET_ROOT \
  --dataset.video_backend=pyav \
  --policy.type=act \
  --policy.push_to_hub=false \
  --output_dir=$OUTPUT_ROOT/${DATASET_NAME}_act \
  --batch_size=64 \
  --steps=50000 \
  --wandb.enable=false \
  --log_freq=20 \
  --save_freq=5000 \
  2>&1 | tee act_${DATASET_NAME}.txt
```

## 10. Pi0 训练

单卡 A100 如果显存不够，优先降低 `--batch_size`，再考虑把 `--policy.gradient_checkpointing=true` 打开。

```bash
source ~/miniforge3/bin/activate lerobot-pi0

torchrun --nproc_per_node=1 \
  $(which lerobot-train) \
  --dataset.repo_id=$DATASET_NAME \
  --dataset.root=$DATASET_ROOT \
  --dataset.video_backend=pyav \
  --policy.type=pi0 \
  --policy.pretrained_path=/home/tt_user/models/pi0_base \
  --policy.push_to_hub=false \
  --policy.dtype=bfloat16 \
  --policy.gradient_checkpointing=false \
  --policy.max_state_dim=26 \
  --policy.max_action_dim=22 \
  --batch_size=8 \
  --steps=50000 \
  --output_dir=$OUTPUT_ROOT/${DATASET_NAME}_pi0 \
  --wandb.enable=false \
  --log_freq=20 \
  --save_freq=5000 \
  2>&1 | tee pi0_${DATASET_NAME}.txt
```

Pi0 FSDP 多卡训练示例：

```bash
source ~/miniforge3/bin/activate lerobot-pi0
export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True

accelerate launch --config_file ~/.config/accelerate/pi0_fsdp.yaml \
  $(which lerobot-train) \
  --dataset.repo_id=$DATASET_NAME \
  --dataset.root=$DATASET_ROOT \
  --dataset.video_backend=pyav \
  --policy.type=pi0 \
  --policy.pretrained_path=/home/tt_user/models/pi0_base \
  --policy.push_to_hub=false \
  --policy.dtype=bfloat16 \
  --policy.gradient_checkpointing=false \
  --policy.max_state_dim=26 \
  --policy.max_action_dim=22 \
  --batch_size=4 \
  --steps=50000 \
  --output_dir=$OUTPUT_ROOT/${DATASET_NAME}_pi0_fsdp \
  --wandb.enable=false \
  --log_freq=20 \
  --save_freq=5000 \
  2>&1 | tee pi0_fsdp_${DATASET_NAME}.txt
```

## 11. XVLA 训练

XVLA 的相机字段需要训练时重命名为模型期望的 `image/image2/image3`：

```bash
source ~/miniforge3/bin/activate lerobot-xvla

torchrun --nproc_per_node=1 \
  $(which lerobot-train) \
  --dataset.repo_id=$DATASET_NAME \
  --dataset.root=$DATASET_ROOT \
  --dataset.video_backend=pyav \
  --job_name=xvla_openarmx \
  --policy.path=/home/tt_user/models/xvla-base \
  --policy.tokenizer_name=/home/tt_user/models/facebook-bart-large \
  --policy.dtype=bfloat16 \
  --policy.action_mode=auto \
  --policy.device=cuda \
  --policy.max_state_dim=26 \
  --policy.max_action_dim=22 \
  --policy.freeze_vision_encoder=false \
  --policy.freeze_language_encoder=false \
  --policy.train_policy_transformer=true \
  --policy.train_soft_prompts=true \
  --policy.push_to_hub=false \
  --policy.empty_cameras=0 \
  --rename_map='{"observation.images.head":"observation.images.image","observation.images.left_wrist":"observation.images.image2","observation.images.right_wrist":"observation.images.image3"}' \
  --batch_size=32 \
  --steps=50000 \
  --output_dir=$OUTPUT_ROOT/${DATASET_NAME}_xvla \
  --wandb.enable=false \
  --log_freq=20 \
  --save_freq=5000 \
  2>&1 | tee xvla_${DATASET_NAME}.txt
```

推理脚本会检查 XVLA checkpoint 是否是 22D action head，并要求 `--policy.action_mode=auto`。

## 12. Pi0.5 训练

单卡训练通常比 Pi0 更吃显存。OOM 时先把 `--batch_size` 降到 `4`。

Pi0.5 同步推理、远程异步 + RTC 推理、视频流编码和详细耗时日志配置，见同目录 `vla推理.md` 的 Pi0.5 推理章节。

```bash
source ~/miniforge3/bin/activate lerobot-pi0.5

torchrun --nproc_per_node=1 \
  $(which lerobot-train) \
  --dataset.repo_id=$DATASET_NAME \
  --dataset.root=$DATASET_ROOT \
  --dataset.video_backend=pyav \
  --policy.type=pi05 \
  --policy.pretrained_path=/home/tt_user/models/pi05_base \
  --policy.push_to_hub=false \
  --policy.dtype=bfloat16 \
  --policy.gradient_checkpointing=false \
  --policy.max_state_dim=26 \
  --policy.max_action_dim=22 \
  --batch_size=8 \
  --steps=50000 \
  --output_dir=$OUTPUT_ROOT/${DATASET_NAME}_pi05 \
  --wandb.enable=false \
  --log_freq=20 \
  --save_freq=2500 \
  2>&1 | tee pi05_${DATASET_NAME}.txt
```

## 13. 下载日志和模型

下载训练日志：

```bash
scp -i "$HOME/下载/id_rsa_2048_206" -P 14187 \
  tt_user@221.238.217.216:/home/tt_user/pi05_${DATASET_NAME}.txt \
  $HOME/loss/pi05/
```

下载模型时复制对应 checkpoint 的 `pretrained_model` 目录，例如：

```text
/home/tt_user/data/outputs/openflex_walk_and_grasp_001_pi05/checkpoints/010000/pretrained_model
```

本地推理脚本需要目录里至少有 `config.json` 和 `model.safetensors`。

## 14. 常见问题

- `nvidias-smi` 是错拼，正确命令是 `nvidia-smi`。
- `--dataset.repo_id` 和 `--dataset.root` 必须指向同一个数据集名称，不能一个是 `openflex_walk_and_grasp_8`，另一个是 `openflex_walk_and_grasp_5_15fps`。
- 采集、训练、推理应使用同一个 schema。当前推荐是 `chassis_lio_act_vel.yaml`。
- `dataset.fps` 建议使用 `15`，和当前相机配置、推理默认值一致。补录时 fps 必须和旧数据集一致。
- 推理和回放前必须关闭 VR 遥操作。
