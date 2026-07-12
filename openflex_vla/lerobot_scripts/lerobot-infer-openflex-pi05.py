#!/usr/bin/env python3
"""Run an OpenFlex PI05 policy through the PI05-compatible recorder copy."""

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


def _load_checkpoint_contract(
    model_path: Path,
) -> tuple[str | None, tuple[int, ...] | None, tuple[int, ...] | None, int | None, int | None, list[str]]:
    with (model_path / "config.json").open() as f:
        config = json.load(f)
    policy_type = config.get("type")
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
    return (
        policy_type,
        state_shape,
        action_shape,
        config.get("max_state_dim"),
        config.get("max_action_dim"),
        sorted(image_keys),
    )


def _build_record_command(
    *,
    lerobot_python: str,
    record_script: Path,
    schema_config: Path,
    camera_config: Path,
    model_path: Path,
    dataset_repo_id: str,
    args: argparse.Namespace,
) -> list[str]:
    cmd = [
        lerobot_python,
        str(record_script),
        f"--schema_config={schema_config}",
        f"--camera_config={camera_config}",
        "--robot.type=openarmx_follower_ros2",
        "--robot.skip_send_action=false",
        f"--robot.ros2.odom_topic={args.odom_topic}",
        f"--dataset.repo_id={dataset_repo_id}",
        f"--dataset.num_episodes={args.num_episodes}",
        f"--dataset.fps={args.fps}",
        f"--dataset.episode_time_s={args.episode_time_s}",
        f"--dataset.single_task={args.task}",
        f"--dataset.push_to_hub={str(args.push_to_hub).lower()}",
        f"--display_data={str(args.display_data).lower()}",
    ]
    async_server_address = getattr(args, "async_server_address", None)
    if async_server_address:
        cmd.extend(
            [
                f"--openflex_async_policy_server={async_server_address}",
                "--openflex_async_policy_type=pi05",
                f"--openflex_async_policy_path={model_path}",
                f"--openflex_async_policy_device={args.async_policy_device}",
                f"--openflex_async_actions_per_chunk={args.async_actions_per_chunk}",
                f"--openflex_async_chunk_size_threshold={args.async_chunk_size_threshold}",
                f"--openflex_async_aggregate_fn={args.async_aggregate_fn}",
            ]
        )
    else:
        cmd.append(f"--policy.path={model_path}")

    if args.display_ip is not None:
        cmd.append(f"--display_ip={args.display_ip}")
    if args.display_port is not None:
        cmd.append(f"--display_port={args.display_port}")
    if async_server_address:
        cmd.extend(arg for arg in args.extra_args if arg != "--" and not arg.startswith("--policy."))
    else:
        cmd.extend(arg for arg in args.extra_args if arg != "--")
    return cmd


def main() -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run an OpenFlex PI05 policy with the PI05-compatible recorder copy. "
            "Default schema is chassis_lio_act_vel: 26-dim state, 3 RGB cameras, 22-dim velocity action."
        )
    )
    parser.add_argument("--model_path", required=True, help="PI05 pretrained_model directory")
    parser.add_argument(
        "--tokenizer_path",
        default=os.environ.get("PI05_TOKENIZER_PATH")
        or os.environ.get("PI0_TOKENIZER_PATH")
        or "/home/openarmx/models/google-paligemma-3b-pt-224",
        help="Local google-paligemma-3b-pt-224 tokenizer path.",
    )
    parser.add_argument("--dataset_repo_id", default="local/eval_openflex_pi05")
    parser.add_argument("--task", default="OpenFlex PI05 deployment")
    parser.add_argument("--schema_config", default=None)
    parser.add_argument("--camera_config", default=None)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--episode_time_s", type=float, default=120.0)
    parser.add_argument("--num_episodes", type=int, default=1)
    parser.add_argument("--odom_topic", default="/fastlio2/lio_odom")
    parser.add_argument("--camera_warmup", default="2")
    parser.add_argument("--disabled_cameras", default="")
    parser.add_argument("--display_data", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--display_ip", default=None)
    parser.add_argument("--display_port", type=int, default=None)
    parser.add_argument(
        "--async_server_address",
        default=None,
        help="Use a remote OpenFlex PI05 async policy server, for example 127.0.0.1:8080.",
    )
    parser.add_argument("--async_policy_device", default="cuda")
    parser.add_argument("--async_actions_per_chunk", type=int, default=50)
    parser.add_argument("--async_chunk_size_threshold", type=float, default=0.5)
    parser.add_argument(
        "--async_aggregate_fn",
        default="weighted_average",
        choices=("weighted_average", "latest_only"),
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

    policy_type, state_shape, action_shape, max_state_dim, max_action_dim, image_keys = (
        _load_checkpoint_contract(model_path)
    )
    if policy_type != "pi05":
        print(f"Expected policy.type=pi05 checkpoint, got {policy_type!r}", file=sys.stderr)
        return 2
    if action_shape != (22,):
        print(f"Expected OpenFlex PI05 action shape (22,), got {action_shape}", file=sys.stderr)
        return 2
    if state_shape != (26,):
        print(f"Expected OpenFlex PI05 state shape (26,), got {state_shape}", file=sys.stderr)
        return 2

    lerobot_python = os.environ.get(
        "LEROBOT_PYTHON", "/home/openarmx/anaconda3/envs/lerobot_pi0/bin/python"
    )
    record_script = openflex_vla_dir / "lerobot_scripts" / "lerobot_record_openflex_pi05_compat.py"
    dataset_repo_id = _resolve_available_dataset_repo_id(args.dataset_repo_id)

    cmd = _build_record_command(
        lerobot_python=lerobot_python,
        record_script=record_script,
        schema_config=schema_config,
        camera_config=camera_config,
        model_path=model_path,
        dataset_repo_id=dataset_repo_id,
        args=args,
    )

    env = _env_with_openflex_paths(workspace_root)
    env["OPENFLEX_DISABLED_CAMERAS"] = args.disabled_cameras
    env["OPENFLEX_CAMERA_WARMUP"] = args.camera_warmup
    if tokenizer_path is not None:
        env["PI05_TOKENIZER_PATH"] = str(tokenizer_path)

    print("Run robot hardware before deployment:")
    print("  ros2 launch openarmx_lerobot wholebody_vla_record.launch.py")
    print("Keep VR teleop stopped during deployment:")
    print("  do not run wholebody_vr_teleop.launch.py")
    if args.async_server_address:
        print("Using remote OpenFlex PI05 async policy server:")
        print(f"  {args.async_server_address}")
    print("Using PI05 checkpoint with the PI05-compatible recorder copy:")
    print(f"  {model_path}")
    if tokenizer_path is not None:
        print("Using tokenizer_path:")
        print(f"  {tokenizer_path}")
    print("Using schema_config:")
    print(f"  {schema_config}")
    print("Using camera_config:")
    print(f"  {camera_config}")
    print("Checkpoint feature contract:")
    print(f"  type: {policy_type}")
    print(f"  state: {state_shape} (max_state_dim={max_state_dim})")
    print(f"  images: {', '.join(image_keys)}")
    print(f"  action: {action_shape} (max_action_dim={max_action_dim})")
    print("Base actions are chassis.kin_vx/kin_vy/kin_wz and publish directly to /cmd_vel.")
    print("Executing:")
    print("  " + " ".join(cmd))

    return subprocess.call(cmd, env=env, cwd=workspace_root)


if __name__ == "__main__":
    raise SystemExit(main())
