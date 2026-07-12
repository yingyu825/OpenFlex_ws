# OpenFlex VLA 推理教程

本文档只包含本地机器人推理部署流程。数据采集、回放、转换和云端训练请看同目录的 `vla训练.md`。

## 1. 推理前检查

本地推理统一从 Openflex 工作区根目录执行。**每开一个新终端，都先执行这一段**：

```bash
cd $HOME/openflex_all/openflex_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

export OPENFLEX_VLA_DIR=$HOME/openflex_all/openflex_ws/src/openflex_vla
export OPENFLEX_SCHEMA=$OPENFLEX_VLA_DIR/config/schemas/chassis_lio_act_vel.yaml
export OPENFLEX_CAMERA_CONFIG=$OPENFLEX_VLA_DIR/config/cameras/cameras_config.yaml
```

推理前必须确认：

1. `wholebody_vla_record.launch.py` 正在运行。
2. `wholebody_vr_teleop.launch.py` 已关闭。
3. Rviz2 或上位机中头部、手臂、升降处于安全初始姿态。
4. 模型目录是某个 checkpoint 下的 `pretrained_model`，目录里有 `config.json` 和 `model.safetensors`。
5. 推理使用的 `schema_config` 和训练时一致。当前推荐是 `chassis_lio_act_vel.yaml`。

### 启动全身系统：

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

如果 checkpoint 是用包含深度图的 schema 训练的，把 `enable_camera_depth:=false` 改成 `true`，并把下面推理命令的 `--schema_config` 换成对应 schema。

## 2. 最新指令和原流程一致性

下面 Pi0、Pi0.5、XVLA 的最新推理指令和原流程基本一致：

- 可以省略 `--schema_config` 和 `--camera_config`，因为三个专用推理脚本默认使用 `src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml` 和 `src/openflex_vla/config/cameras/cameras_config.yaml`。
- `--fps 60` 和当前训练教程推荐的 `15fps` 不同。如果 checkpoint 确认是按 60Hz 推理节奏测试的，可以按最新指令用 60；如果训练数据是 `*_5_15` 或相机仍按 15fps 发布，优先用 `--fps 15`。
- XVLA 的 task 文案从 `cup` 改成了 `gpu`，这是任务语义变化，不是流程变化。推理时要和训练数据里的任务描述保持一致。
- Pi0.5 不写 `--display_data` 时默认就是关闭显示；需要显示再加 `--display_data`。

## 3. ACT 推理

ACT 使用通用推理入口 `lerobot-infer-openflex.py`。默认 LeRobot Python 是 `/home/openarmx/anaconda3/envs/lerobot/bin/python`，如果环境不同可通过 `LEROBOT_PYTHON` 覆盖。

无日志版本：

```bash
./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py \
  --schema_config=$OPENFLEX_SCHEMA \
  --camera_config=$OPENFLEX_CAMERA_CONFIG \
  --model_path=$HOME/outputs/act/openflex_walk_and_grasp_001/checkpoints/050000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_openflex_act_001 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 120 \
  --num_episodes 1 \
  -- --policy.device=cuda
```

带日志版本：

```bash
mkdir -p logs

./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py \
  --schema_config=$OPENFLEX_SCHEMA \
  --camera_config=$OPENFLEX_CAMERA_CONFIG \
  --model_path=$HOME/outputs/act/openflex_walk_and_grasp_001/checkpoints/050000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_openflex_act_001 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 120 \
  --num_episodes 1 \
  -- --policy.device=cuda \
  2>&1 | tee logs/lerobot_infer_act_$(date +%Y%m%d_%H%M%S).log
```

## 4. Pi0 推理

Pi0 使用专用兼容入口 `lerobot-infer-openflex-pi0.py`。它会检查 checkpoint 的 `config.json`、`model.safetensors`，并打印 state/image/action contract。

最新推理指令：

```bash

mkdir -p logs

PI0_TOKENIZER_PATH=/home/openarmx/models/google-paligemma-3b-pt-224 \
LEROBOT_PYTHON=/home/openarmx/anaconda3/envs/lerobot_pi0/bin/python \
PYTHONNOUSERSITE=1 \
./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex-pi0.py \
  --model_path=/home/openarmx/outputs/pi0/openflex_walk_and_grasp_5_15/005000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_openflex_pi0_vel_5_15_0529 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --num_episodes 1 \
  --episode_time_s 120 \
  -- --policy.device=cuda \
  2>&1 | tee logs/lerobot_infer_pi0_$(date +%Y%m%d_%H%M%S).log
```

`PI0_TOKENIZER_PATH` 也可以写成显式参数：

```bash
  --tokenizer_path=$HOME/models/google-paligemma-3b-pt-224
```

## 5. XVLA 推理

XVLA 使用专用兼容入口 `lerobot-infer-openflex-xvla.py`。它会自动使用训练时同样的相机重命名：

```text
observation.images.head        -> observation.images.image
observation.images.left_wrist  -> observation.images.image2
observation.images.right_wrist -> observation.images.image3
```

推理脚本会拒绝非 22D action head 的 checkpoint。正确训练参数应包含 `--policy.action_mode=auto --policy.max_action_dim=22`。

最新推理指令：

```bash
mkdir -p logs

LEROBOT_PYTHON=/home/openarmx/anaconda3/envs/lerobot_xvla/bin/python \
PYTHONNOUSERSITE=1 \
./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex-xvla.py \
  --model_path=/home/openarmx/outputs/xvla/005000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_openflex_xvla99 \
  --task "Walk to the table and pick up the gpu" \
  --fps 15 \
  --num_episodes 1 \
  --episode_time_s 120 \
  -- --policy.device=cuda \
  2>&1 | tee logs/lerobot_infer_xvla_$(date +%Y%m%d_%H%M%S).log
```

没有显式设置 `XVLA_TOKENIZER_PATH` 时，脚本默认使用 `/home/openarmx/models/facebook-bart-large`。

旧 XVLA checkpoint 如果不是完整 22D action head，不建议上机。临时调试才使用：

```bash
  --allow_legacy_20d_action_padding
```



## 6. Pi0.5 推理

Pi0.5 使用专用兼容入口 `lerobot-infer-openflex-pi05.py`。脚本会检查 `policy.type=pi05`、state shape `(26,)` 和 action shape `(22,)`。

### 6.1 同步本地推理

同步本地推理只启动一个终端，不启动 Pi0.5 async policy server，也不要传 `--async_server_address`。模型会在 recorder 进程内通过 `--policy.device=cuda` 加载。

```bash
mkdir -p logs

PI05_TOKENIZER_PATH=/home/openarmx/models/google-paligemma-3b-pt-224 \
LEROBOT_PYTHON=/home/openarmx/anaconda3/envs/lerobot_pi0/bin/python \
PYTHONNOUSERSITE=1 \
./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex-pi05.py \
  --schema_config=$OPENFLEX_VLA_DIR/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=$OPENFLEX_VLA_DIR/config/cameras/cameras_config.yaml \
  --model_path=/home/openarmx/outputs/pi0.5/010000/pretrained_model \
  --dataset_repo_id=YOUR_NAME/eval_debug_sync_pi05 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 30 \
  --num_episodes 1 \
  -- --policy.device=cuda \
  2>&1 | tee logs/pi05_sync_client_$(date +%Y%m%d_%H%M%S).log
```

需要显示数据时，在 `--num_episodes 1` 后加 `--display_data`。显示会增加负载，上机排障时再打开。

### 6.2 远程异步 + RTC 推理

远程异步推理使用两个终端：终端 1 跑 Pi0.5 policy server，负责加载模型、Async Inference 和 RTC；终端 2 跑 OpenFlex recorder/client，负责 ROS2 observation、动作发送和 eval dataset 记录。

终端 1：启动 Pi0.5 policy server：

```bash
cd $HOME/openflex_all/openflex_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p logs

export PI05_TOKENIZER_PATH=/home/openarmx/models/google-paligemma-3b-pt-224

/home/openarmx/anaconda3/envs/lerobot_pi0/bin/python \
src/openflex_vla/lerobot_scripts/lerobot_async_policy_server_openflex_pi05.py \
  --host=127.0.0.1 \
  --port=8080 \
  --fps=15 \
  --rtc.enabled=true \
  --rtc.execution_horizon=10 \
  --rtc.max_guidance_weight=1.0 \
  --rtc.prefix_attention_schedule=exp \
  2>&1 | tee logs/pi05_async_server_$(date +%Y%m%d_%H%M%S).log
```

终端 2：启动 OpenFlex 推理 client：

```bash
cd $HOME/openflex_all/openflex_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p logs

export OPENFLEX_VLA_DIR=$HOME/openflex_all/openflex_ws/src/openflex_vla
export OPENFLEX_SCHEMA=$OPENFLEX_VLA_DIR/config/schemas/chassis_lio_act_vel.yaml
export OPENFLEX_CAMERA_CONFIG=$OPENFLEX_VLA_DIR/config/cameras/cameras_config.yaml

PI05_TOKENIZER_PATH=/home/openarmx/models/google-paligemma-3b-pt-224 \
LEROBOT_PYTHON=/home/openarmx/anaconda3/envs/lerobot_pi0/bin/python \
PYTHONNOUSERSITE=1 \
./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex-pi05.py \
  --schema_config=$OPENFLEX_SCHEMA \
  --camera_config=$OPENFLEX_CAMERA_CONFIG \
  --model_path=/home/openarmx/outputs/pi0.5/010000/pretrained_model \
  --dataset_repo_id=local/eval_debug_async_rtc_pi05 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 30 \
  --num_episodes 1 \
  --async_server_address=127.0.0.1:8080 \
  --async_policy_device=cuda \
  --async_actions_per_chunk=50 \
  --async_chunk_size_threshold=0.5 \
  --async_aggregate_fn=weighted_average \
  -- \
  --dataset.streaming_encoding=true \
  --dataset.encoder_threads=2 \
  2>&1 | tee logs/pi05_async_client_$(date +%Y%m%d_%H%M%S).log
```

### 6.3 调试日志

需要拆分主循环、相机和 Pi0.5 推理耗时时，把下面这些环境变量加在同步或异步 client 命令前：

```bash
OPENFLEX_RECORD_TIMING=1 \
OPENFLEX_RECORD_TIMING_INTERVAL_S=1 \
OPENFLEX_RECORD_TIMING_TRACE_LOOPS=20 \
OPENFLEX_CAMERA_TIMING=1 \
OPENFLEX_PREDICT_TIMING=1 \
OPENFLEX_PREDICT_TIMING_TRACE_LOOPS=20 \
PI05_TOKENIZER_PATH=/home/openarmx/models/google-paligemma-3b-pt-224 \
LEROBOT_PYTHON=/home/openarmx/anaconda3/envs/lerobot_pi0/bin/python \
PYTHONNOUSERSITE=1 \
./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex-pi05.py \
  ...
```

日志变量说明：

- `OPENFLEX_RECORD_TIMING=1`：开启主循环分阶段耗时，打印 `[TIMING] ... get_obs=... predict=... send=... add_frame=...`。慢于目标 FPS 触发 warning 时，也会强制打印对应 loop 的耗时。
- `OPENFLEX_RECORD_TIMING_INTERVAL_S=1`：正常情况下每 1 秒打印一次 `[TIMING]`。
- `OPENFLEX_RECORD_TIMING_TRACE_LOOPS=20`：前 20 个 loop 每轮都打印，适合看启动阶段。
- `OPENFLEX_CAMERA_TIMING=1`：打印每个相机读取耗时 `[CAMERA_TIMING] ... read_ms=... status=...`，用于判断是不是相机卡住。
- `OPENFLEX_PREDICT_TIMING=1`：展开 Pi0.5 推理内部耗时，打印 `[PI05_PREDICT_TIMING] ... prepare_observation=... preprocessor=... select_action=... postprocessor=...`。
- `OPENFLEX_PREDICT_TIMING_TRACE_LOOPS=20`：前 20 次推理每次都打印，之后慢推理或队列 refill 时打印。

### 6.4 参数说明

同步和异步的关键区别：

- 同步本地推理：不传 `--async_server_address`，脚本会把 `--model_path` 转成 recorder 的 `--policy.path`，并在本进程里推理。
- 远程异步推理：传 `--async_server_address=127.0.0.1:8080`，脚本会改用 remote async policy client，终端 1 的 server 负责模型推理。

异步参数：

- `--async_policy_device=cuda`：server 端加载 policy 使用 CUDA。
- `--async_actions_per_chunk=50`：每次 server 返回 50 步 action chunk。
- `--async_chunk_size_threshold=0.5`：client action queue 低于 50% 时发送新 observation。
- `--async_aggregate_fn=weighted_average`：重叠 timestep 使用官方 async 风格加权聚合。

RTC 参数：

- `--rtc.enabled=true`：在 server 端开启 RTC。
- `--rtc.execution_horizon=10`：RTC 使用的执行 horizon。
- `--rtc.max_guidance_weight=1.0`：RTC guidance 权重，先用保守值。
- `--rtc.prefix_attention_schedule=exp`：使用官方示例里更推荐的 exp schedule。

视频流编码参数要放在 `--` 后面，转发给 recorder：

```bash
--dataset.streaming_encoding=true \
--dataset.encoder_threads=2
```

这会边采集边编码视频，减少 episode 结束后保存等待。一般异步调试建议打开；同步短时排障可以按需打开。

参数建议：

- 保守首跑：`async_actions_per_chunk=50`、`async_chunk_size_threshold=0.5`、`async_aggregate_fn=weighted_average`、`rtc.execution_horizon=10`、`rtc.max_guidance_weight=1.0`、`rtc.prefix_attention_schedule=exp`、`episode_time_s=30`。
- 动作响应慢：尝试 `--async_chunk_size_threshold=0.7` 或 `--rtc.execution_horizon=8`。
- 动作抖动明显：尝试 `--rtc.max_guidance_weight=0.5`，并保持 `--async_aggregate_fn=weighted_average`。
- Queue 容易空或 server 推理慢：尝试 `--async_actions_per_chunk=60` 和 `--async_chunk_size_threshold=0.7`。

Eval 数据集命名仍由 `--dataset_repo_id` 控制。建议调试时用 `local/debug_sync_pi05` 或 `local/debug_async_rtc_pi05`；如果同名目录已存在，脚本会自动追加时间戳，详见下一节。

## 7. Eval 数据集命名

推理会临时录制 eval 数据集。路径通常在：

```text
$HOME/.cache/huggingface/lerobot/YOUR_NAME/eval_openflex_pi05_001/
```

如果 `--dataset_repo_id` 对应目录已存在，推理脚本会自动追加时间戳，例如：

```text
YOUR_NAME/eval_openflex_pi05_001_20260605_153012
```

不需要手动删除旧 eval 目录。

## 8. 常用诊断命令

检查节点和话题：

```bash
ros2 node list | sort
ros2 topic list -t | sort
ros2 topic hz /joint_states --window 5
ros2 topic hz /fastlio2/lio_odom --window 5
ros2 topic hz /cam_left/color/image/compressed --window 5
ros2 topic hz /cam_right/color/image/compressed --window 5
ros2 topic hz /cam_head/color/image/compressed --window 5
```

确认 VR 是否还在运行：

```bash
ps -eo pid,etime,cmd | rg "wholebody_vr_teleop|lerobot_record|lerobot-infer"
```

查看 GPU：

```bash
nvidia-smi
```

## 9. 常见问题

- 机器人抖动：通常是 VR 遥操作没关，先停掉 `wholebody_vr_teleop.launch.py`。
- checkpoint 维度不匹配：训练和推理 schema 不一致，或训练时 `max_state_dim/max_action_dim` 写错。当前推荐是 state 26D、action 22D。
- XVLA 推理报 action head 错误：重新按训练教程使用 `--policy.action_mode=auto --policy.max_action_dim=22` 训练。
- 相机超时：确认 `wholebody_vla_record.launch.py` 正在运行，且 `camera_config` 和训练/推理命令一致。
- 深度图相关报错：RGB-only schema 不要打开深度；depth schema 必须启动 `enable_camera_depth:=true`。
- 本地 eval 数据集已存在：脚本会自动改名，不需要删除。
