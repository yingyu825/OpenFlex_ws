#!/usr/bin/env python3
"""Run an OpenFlex PI0 policy through the PI0-compatible recorder copy."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import subprocess
import sys
from pathlib import Path


def _env_with_openflex_paths(workspace_root: Path) -> dict[str, str]:
    env = os.environ.copy()
    env["PYTHONNOUSERSITE"] = "1"
    openflex_vla_src = workspace_root / "src" / "openflex_vla"
    paths = [
        openflex_vla_src / "lerobot_robot_openflex_follower_ros2",
        openflex_vla_src / "lerobot_teleoperator_openflex_leader_ros2",
        openflex_vla_src / "openarmx_lerobot",
    ]
    existing = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = ":".join(str(p) for p in paths) + (f":{existing}" if existing else "")
    env.setdefault("OPENFLEX_DISABLED_CAMERAS", "")
    env.setdefault("OPENFLEX_CAMERA_WARMUP", "2")
    return env


def _hf_lerobot_home() -> Path:
    hf_home = Path(os.environ.get("HF_HOME", Path.home() / ".cache" / "huggingface")).expanduser()
    return Path(os.environ.get("HF_LEROBOT_HOME", hf_home / "lerobot")).expanduser()


def _dataset_path(repo_id: str) -> Path | None:
    repo_id = repo_id.strip()
    if not repo_id:
        return None
    path = Path(repo_id).expanduser()
    if path.is_absolute() or repo_id.startswith("."):
        return path
    return _hf_lerobot_home() / repo_id


def _timestamped_repo_id(repo_id: str, suffix: str = "") -> str:
    timestamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    if "/" in repo_id and not Path(repo_id).is_absolute():
        namespace, name = repo_id.rsplit("/", 1)
        return f"{namespace}/{name}_{timestamp}{suffix}"
    return f"{repo_id}_{timestamp}{suffix}"


def _resolve_available_dataset_repo_id(repo_id: str) -> str:
    dataset_path = _dataset_path(repo_id)
    if dataset_path is None or not dataset_path.exists():
        return repo_id

    for index in range(1000):
        suffix = "" if index == 0 else f"_{index}"
        candidate = _timestamped_repo_id(repo_id, suffix=suffix)
        candidate_path = _dataset_path(candidate)
        if candidate_path is not None and not candidate_path.exists():
            break
    else:
        raise RuntimeError(f"Could not find an available timestamped dataset repo id for {repo_id!r}")

    print("Requested eval dataset already exists; using a timestamped repo id instead:", file=sys.stderr)
    print(f"  requested: {repo_id}", file=sys.stderr)
    print(f"  existing:  {dataset_path}", file=sys.stderr)
    print(f"  selected:  {candidate}", file=sys.stderr)
    return candidate


def _load_checkpoint_shapes(model_path: Path) -> tuple[tuple[int, ...] | None, tuple[int, ...] | None, list[str]]:
    config_path = model_path / "config.json"
    with config_path.open() as f:
        config = json.load(f)
    state_shape = None
    action_shape = None
    image_keys: list[str] = []
    for key, feature in config.get("input_features", {}).items():
        if key == "observation.state":
            state_shape = tuple(int(v) for v in feature.get("shape", []))
        if key.startswith("observation.images."):
            image_keys.append(key)
    action = config.get("output_features", {}).get("action")
    if isinstance(action, dict):
        action_shape = tuple(int(v) for v in action.get("shape", []))
    return state_shape, action_shape, sorted(image_keys)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run an OpenFlex PI0 policy with the PI0-compatible recorder copy. "
            "Default schema is chassis_lio_act_vel: 26-dim state, 3 RGB cameras, 22-dim velocity action."
        )
    )
    parser.add_argument("--model_path", required=True, help="PI0 pretrained_model directory")
    parser.add_argument(
        "--tokenizer_path",
        default=os.environ.get("PI0_TOKENIZER_PATH"),
        help=(
            "Local google-paligemma-3b-pt-224 tokenizer path. "
            "Defaults to PI0_TOKENIZER_PATH when set."
        ),
    )
    parser.add_argument("--dataset_repo_id", default="local/eval_openflex_pi0")
    parser.add_argument("--task", default="OpenFlex PI0 deployment")
    parser.add_argument(
        "--schema_config",
        default=None,
        help=(
            "OpenFlex schema YAML used by the trained PI0 policy. Defaults to "
            "src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml."
        ),
    )
    parser.add_argument(
        "--camera_config",
        default=None,
        help=(
            "OpenFlex camera YAML. Defaults to "
            "src/openflex_vla/config/cameras/cameras_config.yaml."
        ),
    )
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--episode_time_s", type=float, default=120.0)
    parser.add_argument("--num_episodes", type=int, default=1)
    parser.add_argument("--odom_topic", default="/fastlio2/lio_odom")
    parser.add_argument("--camera_warmup", default="2")
    parser.add_argument(
        "--disabled_cameras",
        default="",
        help="Comma-separated cameras to disable. Keep empty unless the checkpoint was trained without them.",
    )
    parser.add_argument(
        "--push_to_hub",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Whether the temporary eval dataset should be pushed to the Hugging Face Hub.",
    )
    parser.add_argument(
        "extra_args",
        nargs=argparse.REMAINDER,
        help="Extra arguments forwarded after `--`, for example -- --policy.device=cuda",
    )
    args = parser.parse_args()

    openflex_vla_dir = Path(__file__).resolve().parents[1]
    workspace_root = openflex_vla_dir.parents[1]
    model_path = Path(args.model_path).expanduser()
    if not model_path.is_dir():
        print(f"Model path does not exist: {model_path}", file=sys.stderr)
        return 2
    if not (model_path / "config.json").is_file():
        print(f"Model path is missing config.json: {model_path}", file=sys.stderr)
        return 2
    if not (model_path / "model.safetensors").is_file():
        print(f"Model path is missing model.safetensors: {model_path}", file=sys.stderr)
        return 2

    default_schema_config = (
        workspace_root
        / "src"
        / "openflex_vla"
        / "config"
        / "schemas"
        / "chassis_lio_act_vel.yaml"
    )
    default_camera_config = (
        workspace_root
        / "src"
        / "openflex_vla"
        / "config"
        / "cameras"
        / "cameras_config.yaml"
    )
    schema_config = Path(args.schema_config).expanduser() if args.schema_config else default_schema_config
    camera_config = Path(args.camera_config).expanduser() if args.camera_config else default_camera_config
    if not schema_config.is_file():
        print(f"schema_config does not exist: {schema_config}", file=sys.stderr)
        return 2
    if not camera_config.is_file():
        print(f"camera_config does not exist: {camera_config}", file=sys.stderr)
        return 2

    tokenizer_path = Path(args.tokenizer_path).expanduser() if args.tokenizer_path else None
    if tokenizer_path is not None and not tokenizer_path.exists():
        print(f"tokenizer_path does not exist: {tokenizer_path}", file=sys.stderr)
        return 2

    state_shape, action_shape, image_keys = _load_checkpoint_shapes(model_path)
    lerobot_python = os.environ.get(
        "LEROBOT_PYTHON", "/home/openarmx/anaconda3/envs/lerobot/bin/python"
    )
    record_script = openflex_vla_dir / "lerobot_scripts" / "lerobot_record_openflex_pi0_compat.py"
    dataset_repo_id = _resolve_available_dataset_repo_id(args.dataset_repo_id)

    cmd = [
        lerobot_python,
        str(record_script),
        f"--schema_config={schema_config}",
        f"--camera_config={camera_config}",
        "--robot.type=openarmx_follower_ros2",
        "--robot.skip_send_action=false",
        f"--robot.ros2.odom_topic={args.odom_topic}",
        f"--policy.path={model_path}",
        f"--dataset.repo_id={dataset_repo_id}",
        f"--dataset.num_episodes={args.num_episodes}",
        f"--dataset.fps={args.fps}",
        f"--dataset.episode_time_s={args.episode_time_s}",
        f"--dataset.single_task={args.task}",
        f"--dataset.push_to_hub={str(args.push_to_hub).lower()}",
    ]
    cmd.extend(arg for arg in args.extra_args if arg != "--")

    env = _env_with_openflex_paths(workspace_root)
    env["OPENFLEX_DISABLED_CAMERAS"] = args.disabled_cameras
    env["OPENFLEX_CAMERA_WARMUP"] = args.camera_warmup
    if tokenizer_path is not None:
        env["PI0_TOKENIZER_PATH"] = str(tokenizer_path)

    print("Run robot hardware before deployment:")
    print("  ros2 launch openarmx_lerobot wholebody_vla_record.launch.py")
    print("Keep VR teleop stopped during deployment:")
    print("  do not run wholebody_vr_teleop.launch.py")
    print("Using PI0 checkpoint with the PI0-compatible recorder copy:")
    print(f"  {model_path}")
    if tokenizer_path is not None:
        print("Using tokenizer_path:")
        print(f"  {tokenizer_path}")
    print("Using schema_config:")
    print(f"  {schema_config}")
    print("Using camera_config:")
    print(f"  {camera_config}")
    print("Checkpoint feature contract:")
    print(f"  state: {state_shape}")
    print(f"  images: {', '.join(image_keys)}")
    print(f"  action: {action_shape}")
    print("Base actions are chassis.kin_vx/kin_vy/kin_wz and publish directly to /cmd_vel.")
    print("Executing:")
    print("  " + " ".join(cmd))

    return subprocess.call(cmd, env=env, cwd=workspace_root)


if __name__ == "__main__":
    raise SystemExit(main())
