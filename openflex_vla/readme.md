# OpenFlex VLA

This directory contains the LeRobot integration for OpenFlex whole-body VLA data collection, teleoperation labeling, and policy replay.

The VLA workflow is intended for short-range mobile manipulation: base fine alignment, lift motion, head observation, and dual-arm manipulation. Long-range navigation and obstacle avoidance should stay in the navigation stack.

## Packages

| Package | Purpose |
| --- | --- |
| `openarmx_lerobot` | Launch files for whole-body recording, cameras, and VR teleop |
| `lerobot_robot_openflex_follower_ros2` | LeRobot Robot/Follower bridge for OpenFlex ROS 2 topics |
| `lerobot_teleoperator_openflex_leader_ros2` | LeRobot Teleoperator/Leader bridge for VR demonstrations |

## Environment

```bash
cd /home/openarmx/openflex_all/openflex_ws
source install/setup.bash
```

## Start Whole-Body Recording System

Default recording startup:

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py
```

This starts integrated hardware, Livox MID-360, FAST-LIO2 odometry, and the four cameras. VR teleop is started separately so it can be stopped without shutting down hardware and sensors.

The default launch publishes RGB only, not depth. To record camera depth, add `enable_camera_depth:=true` when starting the system and use a schema with `depth: true`, such as `obs_all_act_all.yaml`, when recording.

Camera hardware settings live in:

```text
src/openflex_vla/config/cameras/cameras_config.yaml
```

That file owns RealSense serial numbers, ROS topics, image sizes, FPS, QoS, and depth visualization ranges. `wholebody_vla_record.launch.py` reads it by default. To use a custom camera file:

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  camera_config:=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml
```

To collect data while also localizing in an existing map, provide all three map arguments. The current default map layout in this workspace is:

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

To enable both map localization and camera depth:

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=true \
  camera_config:=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

When `pcd_path`, `map_yaml`, and `initial_pose` are all empty, map localization is disabled. When all three are provided, the launch also starts `map_server` and ICP localization, publishing the `map -> odom` TF.

If you use a named map directory, make sure both files exist before launching:

```bash
export MAP_NAME=your_map
test -f "$HOME/openflex_all/openflex_maps/3d/$MAP_NAME/map.pcd"
test -f "$HOME/openflex_all/openflex_maps/2d/$MAP_NAME/map.yaml"
```

Then launch with the matching named paths:

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/$MAP_NAME/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/$MAP_NAME/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

## Start VR Teleoperation

Start VR teleoperation only for demonstration recording. Do not run this node during policy deployment; stop it with `Ctrl+C` first if it is still running, otherwise VR commands and policy outputs will write control topics at the same time and the robot can jitter.

```bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py
```

For recording, use slower base motion:

```bash
ros2 launch openarmx_lerobot wholebody_vr_teleop.launch.py \
  vr_max_linear_speed:=0.2 \
  vr_boost_linear_speed:=0.35 \
  vr_max_angular_speed:=0.5 \
  vr_linear_expo:=2.0 \
  vr_angular_expo:=2.5
```

## Pre-Record Checks

```bash
ros2 topic hz /joint_states
ros2 topic hz /fastlio2/lio_odom
ros2 topic hz /cam_left/color/image/compressed
ros2 topic hz /cam_right/color/image/compressed
ros2 topic hz /cam_head/color/image/compressed
ros2 topic hz /cam_base/color/image/compressed
```

Only check depth after launching with `enable_camera_depth:=true`:

```bash
ros2 topic list | grep depth
ros2 topic hz /cam_left/depth/image
ros2 topic hz /cam_right/depth/image
ros2 topic hz /cam_head/depth/image
ros2 topic hz /cam_base/depth/image
```

The default RViz2 config now has both `Cameras` and `DepthCameras` groups. The four depth displays are disabled by default. After launching with `enable_camera_depth:=true` and confirming `/cam_*/depth/image` has data, enable `LeftWristDepth`, `RightWristDepth`, `HeadDepth`, or `BaseDepth` under `DepthCameras` in the RViz2 left panel.

If map localization is enabled:

```bash
ros2 run tf2_ros tf2_echo map odom
```

## Record Dataset

Use the local recorder so episode-local odometry reset hooks are available. The
recommended path is to pass one shared schema YAML. The follower uses it to
select observations and cameras; the teleoperator uses the same file to select
action channels.

```bash
OPENFLEX_KEY_DEBOUNCE_S=2.0 \
OPENFLEX_KEY_MIN_SEGMENT_S=3.0 \
./scripts/lerobot-record-openflex.sh \
  --schema_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml \
  --camera_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  --robot.type=openarmx_follower_ros2 \
  --robot.skip_send_action=true \
  --teleop.type=openarmx_leader_ros2 \
  --dataset.repo_id=YOUR_NAME/openflex_walk_and_grasp \
  --dataset.num_episodes=50 \
  --dataset.fps=15 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=10 \
  --dataset.single_task="Walk to the table and pick up the cup"
```

Keep `--robot.skip_send_action=true` during recording because real robot motion is controlled by VR teleop.

The recorder wrapper does not write a log file by default; stdout/stderr stay in
the terminal. Set `OPENFLEX_RECORD_LOG_FILE` only when you want to save or
monitor a live run:

```bash
export OPENFLEX_RECORD_LOG_FILE=/home/openarmx/openflex_all/openflex_ws/logs/current_record.log
```

Keyboard control follows the LeRobot convention, with OpenFlex debouncing:

```text
Right arrow  finish the current record/reset segment early
Left arrow   discard and rerecord the current episode
Esc          stop recording
```

The default debounce ignores repeated control-key events within `2.0s` and
ignores right/left arrow events during the first `3.0s` of each record/reset
segment. Tune it when recording over remote desktop:

```bash
export OPENFLEX_KEY_DEBOUNCE_S=2.0
export OPENFLEX_KEY_MIN_SEGMENT_S=3.0
```

Signal control is also available and is not delayed by the keyboard minimum
segment window:

```bash
kill -SIGUSR1 <pid>  # finish and save current episode
kill -SIGUSR2 <pid>  # discard and rerecord current episode
kill -SIGINT  <pid>  # stop recording
```

### Schema Config

Shared schema files live in:

```text
src/openflex_vla/config/schemas/
```

Schemas only control dataset channel switches: observations/actions, whether each camera is enabled, and whether RGB/depth is recorded. Do not put camera hardware fields in schemas; keep serial numbers, topics, sizes, FPS, and QoS in `src/openflex_vla/config/cameras/cameras_config.yaml`.

Current presets:

| File | Purpose |
| --- | --- |
| `chassis_lio_act_vel.yaml` | Recommended default. Records episode-local LIO pose, LIO twist, arms, head, lift, and right-wrist/left-wrist/head RGB cameras. Base action is `/cmd_vel` velocity. |
| `chassis_lio_velocity_only_act_vel.yaml` | Narrow chassis-velocity preset. Chassis observation keeps only `chassis.lio_vx/vy/wz`, IMU and lift scalars are disabled, and base action is `/cmd_vel` velocity. Use it when converting old datasets for policies that only need LIO velocity. |
| `obs_all_act_all_rgb_only.yaml` | Full observation/action preset with RGB cameras only. Use this with the default `wholebody_vla_record.launch.py` when depth is not required. |
| `obs_all_act_all.yaml` | Full capture preset. Also enables map pose, wheel/FK odom twist, IMU, and camera depth streams. |

With `chassis_lio_act_vel.yaml`, the chassis channels are:

| Type | Feature names | Source |
| --- | --- | --- |
| Observation | `chassis.lio_odom_x/y/theta` | `/fastlio2/lio_odom` pose, reset to episode-local origin by `begin_episode()` |
| Observation | `chassis.lio_vx/vy/wz` | `/fastlio2/lio_odom` twist |
| Action | `chassis.kin_vx/kin_vy/kin_wz` | VR `/cmd_vel`, replay publishes back to `/cmd_vel` |

Camera entries use `enabled` as the total switch and `rgb` / `depth` as sub-switches. If `enabled: false`, that camera records no RGB or depth image even if a sub-switch is true.

Camera fields such as `serial_no`, `rgb_topic`, `depth_topic`, `width`, `height`, `fps`, and `qos_reliability` are maintained in `cameras_config.yaml`, not in schemas.

The current presets keep the base camera hardware entry in `cameras_config.yaml`, but set `base.enabled: false` in schemas, so LeRobot datasets do not record the base camera by default. To record it, change only the schema switch to `base.enabled: true`.

Depth currently uses raw `sensor_msgs/Image` topics such as `/cam_head/depth/image`. RGB supports `/compressed`, but depth compressed is not published by `camera_publisher.launch.py` and `Ros2Camera` does not decode depth `CompressedImage` yet. Do not point `depth_topic` at `/compressed` unless both publisher and subscriber are extended.

The one-shot VLA launch does not publish depth by default. This keeps USB, DDS, and Rerun display load predictable when four RealSense cameras are active. If you use a schema with `depth: true`, such as `obs_all_act_all.yaml`, launch the system with depth enabled:

```bash
ros2 launch openarmx_lerobot wholebody_vla_record.launch.py \
  enable_camera_depth:=true \
  camera_config:=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/cameras/cameras_config.yaml \
  pcd_path:="$HOME/openflex_all/openflex_maps/3d/map.pcd" \
  map_yaml:="$HOME/openflex_all/openflex_maps/2d/map.yaml" \
  initial_pose:="[0.0,0.0,0.0,0.0,0.0,0.0]"
```

Depth recording requires all three pieces to match: start the system with `enable_camera_depth:=true`, record with `obs_all_act_all.yaml` or another schema whose camera entries have `depth: true`, and pass the same `--camera_config` to the recorder. If one piece is missing, LeRobot observations will not contain the expected depth frames.

If you need full state/action channels but no depth, record with:

```bash
--schema_config=/home/openarmx/openflex_all/openflex_ws/src/openflex_vla/config/schemas/obs_all_act_all_rgb_only.yaml
```

`lerobot_robot_openflex_follower_ros2/config.py` is still used and should not be deleted. It provides the follower dataclass, ROS 2 defaults, and fallback camera values when no YAML is used. In normal recording, `--schema_config` controls camera switches, while `--camera_config` supplies serial numbers, topics, image sizes, FPS, QoS, and depth visualization ranges.

## Save Training Logs

LeRobot offline training prints loss, learning rate, and timing metrics to the terminal by default. Use `tee` when starting training so stdout/stderr are also saved to a log file. This is the cloud 8-GPU ACT training command that completed successfully:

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

Use `2>&1`, not `2>1`: `2>&1` merges stderr into stdout before piping to `tee`, while `2>1` writes stderr to a file named `1`.

When resuming training and appending to one fixed log file, use `tee -a`:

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

## Convert Recorded Datasets

If you already recorded a large dataset but only want the observation/action channels selected by the current schema for training or deployment, convert the LeRobot dataset with the schema conversion script:

```bash
cd /home/openarmx/openflex_all/openflex_ws

./scripts/convert_dataset_action_to_future_odom.py \
  --dataset /home/openarmx/.cache/huggingface/lerobot/local/YOUR_DATASET \
  --output-dataset /home/openarmx/.cache/huggingface/lerobot/local/YOUR_DATASET_lio_vel \
  --schema-config chassis_lio_velocity_only_act_vel \
  --overwrite-output
```

Check the conversion plan without writing files:

```bash
./scripts/convert_dataset_action_to_future_odom.py \
  --dataset /home/openarmx/.cache/huggingface/lerobot/local/YOUR_DATASET \
  --schema-config chassis_lio_velocity_only_act_vel \
  --dry-run
```

`--schema-config` accepts a file name, file stem, or full path under `src/openflex_vla/config/schemas/`. With a schema, the script updates:

```text
data/*/*.parquet
meta/info.json
meta/stats.json
meta/episodes/*/*.parquet
```

Field mapping rules:

| Target field | Compatible source in old datasets |
| --- | --- |
| `chassis.lio_vx/vy/wz` | `x.vel/y.vel/theta.vel` |
| `chassis.kin_vx/vy/wz` | Prefer old action `x.vel/y.vel/theta.vel` or `base_vx/base_vy/base_wz` |
| `chassis.kin_vx/vy/wz` | If old action is `base_target_*` or `base_path_*`, the script derives approximate velocity from the future pose/path using `--base-trajectory-dt` |

If the old dataset lacks scalar fields requested by the new schema, the script fails by default. Only add this when filling missing values with `0.0` is acceptable:

```bash
--allow-missing
```

Without `--schema-config`, the script keeps its legacy behavior: preserve the first `--arm-head-dims` action dimensions and replace the base action suffix with future `base_target_x/y/theta`.

### Converter GUI

You can also use the PyQt5 GUI to select the dataset, schema, and output directory, or generate a schema from checkboxes:

```bash
cd /home/openarmx/openflex_all/openflex_ws
./scripts/openflex_dataset_converter_gui.py
```

The GUI “check config” button runs the equivalent of `--dry-run`, printing output dimensions, feature names, and camera switches. “Start conversion” calls the same converter script. Generated schemas are saved by default to:

```text
src/openflex_vla/config/schemas/gui_dataset_convert.yaml
```

## Replay

Before replay, stop the VR teleop launch. Set the follower to send actions:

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

With `chassis_lio_act_vel.yaml`, base actions are `chassis.kin_vx/kin_vy/kin_wz` and replay publishes directly to `/cmd_vel`; the old `/vla/base_path` tracking chain is not required.

## Policy Deployment

Deployment should be documented separately from replay because it reads live observations, runs the policy, and sends the predicted action to the robot.

During deployment, keep only hardware/perception nodes such as `wholebody_vla_record.launch.py` running. Do not start `wholebody_vr_teleop.launch.py`; stop it first if it is already running, otherwise VR commands and policy outputs can both write control topics such as `/cmd_vel`, which can make the robot jitter during inference.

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

If the local eval dataset directory for `--dataset_repo_id` already exists, the inference wrapper automatically appends a timestamp to the repo name, for example `YOUR_NAME/eval_openflex_walk_and_grasp_8_20260520_153012`, so the old dataset does not need to be deleted manually.

Keep `wholebody_vla_record.launch.py` running and stop `wholebody_vr_teleop.launch.py` before deployment. With the recommended schema, predicted base velocity is sent directly to `/cmd_vel`.
