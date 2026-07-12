#!/usr/bin/env python3
"""Run an OpenFlex XVLA policy through the XVLA-compatible recorder copy."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import subprocess
import sys
from pathlib import Path

XVLA_RENAME_MAP = {
    "observation.images.head": "observation.images.image",
    "observation.images.left_wrist": "observation.images.image2",
    "observation.images.right_wrist": "observation.images.image3",
}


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


def _load_checkpoint_contract(
    model_path: Path,
) -> tuple[tuple[int, ...] | None, tuple[int, ...] | None, int | None, str | None, list[str]]:
    with (model_path / "config.json").open() as f:
        config = json.load(f)
    state_shape = None
    action_shape = None
    raw_max_action_dim = config.get("max_action_dim")
    max_action_dim = int(raw_max_action_dim) if raw_max_action_dim is not None else None
    action_mode = config.get("action_mode")
    image_keys: list[str] = []
    for key, feature in config.get("input_features", {}).items():
        if key == "observation.state":
            state_shape = tuple(int(v) for v in feature.get("shape", []))
        if key.startswith("observation.images."):
            image_keys.append(key)
    action = config.get("output_features", {}).get("action")
    if isinstance(action, dict):
        action_shape = tuple(int(v) for v in action.get("shape", []))
    return state_shape, action_shape, max_action_dim, action_mode, sorted(image_keys)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run an OpenFlex XVLA policy with the XVLA-compatible recorder copy. "
            "Default schema is chassis_lio_act_vel: OpenFlex full robot state, 3 RGB cameras, velocity base action."
        )
    )
    parser.add_argument("--model_path", required=True, help="XVLA pretrained_model directory")
    parser.add_argument(
        "--tokenizer_path",
        default=os.environ.get("XVLA_TOKENIZER_PATH", "/home/openarmx/models/facebook-bart-large"),
        help="Local facebook-bart-large tokenizer path. Defaults to XVLA_TOKENIZER_PATH or /home/openarmx/models/facebook-bart-large.",
    )
    parser.add_argument("--dataset_repo_id", default="local/eval_openflex_xvla")
    parser.add_argument("--task", default="OpenFlex XVLA deployment")
    parser.add_argument("--schema_config", default=None)
    parser.add_argument("--camera_config", default=None)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--episode_time_s", type=float, default=120.0)
    parser.add_argument("--num_episodes", type=int, default=1)
    parser.add_argument("--odom_topic", default="/fastlio2/lio_odom")
    parser.add_argument("--camera_warmup", default="2")
    parser.add_argument("--disabled_cameras", default="")
    parser.add_argument(
        "--allow_legacy_20d_action_padding",
        action="store_true",
        help=(
            "Temporarily allow old XVLA checkpoints whose action head is smaller than the "
            "22D OpenFlex schema. Missing channels are padded to zero after unnormalization. "
            "Leave this off for correctly retrained 22D checkpoints."
        ),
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

    tokenizer_path = Path(args.tokenizer_path).expanduser()
    if not tokenizer_path.exists():
        print(f"tokenizer_path does not exist: {tokenizer_path}", file=sys.stderr)
        return 2

    state_shape, action_shape, max_action_dim, action_mode, image_keys = _load_checkpoint_contract(model_path)
    action_dim = action_shape[-1] if action_shape else None
    if action_dim != 22:
        print(
            f"Expected an OpenFlex XVLA checkpoint with output_features.action shape [22], got {action_shape}.",
            file=sys.stderr,
        )
        return 2
    if str(action_mode).lower() != "auto" and not args.allow_legacy_20d_action_padding:
        print(
            "Expected an OpenFlex XVLA checkpoint trained with --policy.action_mode=auto.",
            file=sys.stderr,
        )
        print(f"  action_mode: {action_mode}", file=sys.stderr)
        print(
            "Use --policy.action_mode=auto --policy.max_action_dim=22 for the 22D OpenFlex schema.",
            file=sys.stderr,
        )
        return 2
    if max_action_dim != action_dim and not args.allow_legacy_20d_action_padding:
        print(
            "This XVLA checkpoint is not a true 22D action-head checkpoint:",
            file=sys.stderr,
        )
        print(f"  output_features.action: {action_shape}", file=sys.stderr)
        print(f"  action_mode: {action_mode}", file=sys.stderr)
        print(f"  max_action_dim: {max_action_dim}", file=sys.stderr)
        print(
            "Retrain/export with --policy.max_action_dim=22. For a temporary old-checkpoint run, "
            "pass --allow_legacy_20d_action_padding.",
            file=sys.stderr,
        )
        return 2
    lerobot_python = os.environ.get(
        "LEROBOT_PYTHON", "/home/openarmx/anaconda3/envs/lerobot_xvla/bin/python"
    )
    record_script = openflex_vla_dir / "lerobot_scripts" / "lerobot_record_openflex_xvla_compat.py"
    dataset_repo_id = _resolve_available_dataset_repo_id(args.dataset_repo_id)

    rename_map_json = json.dumps(XVLA_RENAME_MAP, separators=(",", ":"))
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
        f"--dataset.rename_map={rename_map_json}",
    ]
    cmd.extend(arg for arg in args.extra_args if arg != "--")

    env = _env_with_openflex_paths(workspace_root)
    env["OPENFLEX_DISABLED_CAMERAS"] = args.disabled_cameras
    env["OPENFLEX_CAMERA_WARMUP"] = args.camera_warmup
    env["XVLA_TOKENIZER_PATH"] = str(tokenizer_path)
    if args.allow_legacy_20d_action_padding:
        env["XVLA_ALLOW_ACTION_DIM_PADDING"] = "1"

    print("Run robot hardware before deployment:")
    print("  ros2 launch openarmx_lerobot wholebody_vla_record.launch.py")
    print("Keep VR teleop stopped during deployment:")
    print("  do not run wholebody_vr_teleop.launch.py")
    print("Using XVLA checkpoint with the XVLA-compatible recorder copy:")
    print(f"  {model_path}")
    print("Using tokenizer_path:")
    print(f"  {tokenizer_path}")
    print("Using schema_config:")
    print(f"  {schema_config}")
    print("Using camera_config:")
    print(f"  {camera_config}")
    print("Checkpoint feature contract:")
    print(f"  state: {state_shape} (XVLA pads/truncates proprio internally to max_state_dim)")
    print(f"  images: {', '.join(image_keys)}")
    print(f"  action: {action_shape}")
    print(f"  action_mode: {action_mode}")
    print(f"  max_action_dim: {max_action_dim}")
    print("Using camera rename_map:")
    print(f"  {rename_map_json}")
    print("Base actions are chassis.kin_vx/kin_vy/kin_wz and publish directly to /cmd_vel.")
    print("Executing:")
    print("  " + " ".join(cmd))

    return subprocess.call(cmd, env=env, cwd=workspace_root)


if __name__ == "__main__":
    raise SystemExit(main())
