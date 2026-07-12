#!/usr/bin/env bash
set -euo pipefail

cd "$HOME/openflex_all/openflex_ws"
source install/setup.bash

export LEROBOT_PYTHON="${LEROBOT_PYTHON:-$HOME/anaconda3/envs/lerobot/bin/python}"

SCHEMA="$HOME/openflex_all/openflex_ws/src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml"
MODEL="$HOME/openflex_all/openflex_models/openflex_walk_and_grasp_8_output/checkpoints/060000/pretrained_model"

exec ./src/openflex_vla/lerobot_scripts/lerobot-infer-openflex.py \
  --schema_config="${SCHEMA}" \
  --camera_config=unused \
  --model_path="${MODEL}" \
  --dataset_repo_id=local/eval_openflex_walk_and_grasp_8 \
  --task "Walk to the table and pick up the cup" \
  --fps 15 \
  --episode_time_s 120 \
  --num_episodes 1
