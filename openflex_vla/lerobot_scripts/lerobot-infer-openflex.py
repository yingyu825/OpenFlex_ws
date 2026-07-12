#!/usr/bin/env python3
"""Run OpenFlex policy inference through LeRobot's record loop.

This wrapper intentionally delegates to `lerobot-record --policy.path`. The
record loop owns policy loading, preprocess/postprocess, normalization, and
mapping the policy action tensor back into the robot action dictionary.
"""

from __future__ import annotations

import argparse
import datetime as dt
import os
import subprocess
import sys
from pathlib import Path


def _find_workspace_root(start: Path) -> Path:
    for candidate in (start, *start.parents):
        if (candidate / "src" / "openflex_vla" / "lerobot_scripts" / "lerobot_record_openflex.py").is_file():
            return candidate
    raise RuntimeError(f"Could not find OpenFlex workspace root from {start}")


def _env_with_openflex_paths(workspace_root: Path) -> dict[str, str]:
    env = os.environ.copy()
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

    print(
        "Requested eval dataset already exists; using a timestamped repo id instead:",
        file=sys.stderr,
    )
    print(f"  requested: {repo_id}", file=sys.stderr)
    print(f"  existing:  {dataset_path}", file=sys.stderr)
    print(f"  selected:  {candidate}", file=sys.stderr)
    return candidate


def main() -> int:
    parser = argparse.ArgumentParser(description="Run OpenFlex policy inference safely")
    parser.add_argument("--model_path", required=True, help="Path or repo id passed to --policy.path")
    parser.add_argument(
        "--schema_config",
        default=None,
        help=(
            "OpenFlex schema YAML used by the trained policy. Defaults to "
            "src/openflex_vla/config/schemas/chassis_lio_act_vel.yaml."
        ),
    )
    parser.add_argument(
        "--camera_config",
        default=None,
        help=(
            "OpenFlex camera YAML with topics, serial numbers, sizes, FPS, and QoS. "
            "Defaults to src/openflex_vla/config/cameras/cameras_config.yaml."
        ),
    )
    parser.add_argument("--dataset_repo_id", default="local/eval_openflex_policy")
    parser.add_argument("--task", default="OpenFlex policy deployment")
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--episode_time_s", type=float, default=120.0)
    parser.add_argument("--num_episodes", type=int, default=1)
    parser.add_argument("--odom_topic", default="/fastlio2/lio_odom")
    parser.add_argument("--enable_head", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--enable_lift", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--enable_base", action=argparse.BooleanOptionalAction, default=True)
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

    workspace_root = _find_workspace_root(Path(__file__).resolve().parent)
    lerobot_python = os.environ.get(
        "LEROBOT_PYTHON", os.path.expanduser("~/anaconda3/envs/lerobot/bin/python")
    )
    scripts_dir = workspace_root / "src" / "openflex_vla" / "lerobot_scripts"
    record_script = scripts_dir / "lerobot_record_openflex.py"
    default_schema = (
        workspace_root
        / "src"
        / "openflex_vla"
        / "config"
        / "schemas"
        / "chassis_lio_act_vel.yaml"
    )
    schema_config = args.schema_config if args.schema_config is not None else str(default_schema)
    default_camera_config = (
        workspace_root
        / "src"
        / "openflex_vla"
        / "config"
        / "cameras"
        / "cameras_config.yaml"
    )
    camera_config = args.camera_config if args.camera_config is not None else str(default_camera_config)
    use_schema = schema_config.strip().lower() not in {"", "none", "null", "false"}
    dataset_repo_id = _resolve_available_dataset_repo_id(args.dataset_repo_id)

    cmd = [
        lerobot_python,
        str(record_script),
        "--robot.type=openarmx_follower_ros2",
        "--robot.skip_send_action=false",
        f"--policy.path={args.model_path}",
        f"--dataset.repo_id={dataset_repo_id}",
        f"--dataset.num_episodes={args.num_episodes}",
        f"--dataset.fps={args.fps}",
        f"--dataset.episode_time_s={args.episode_time_s}",
        f"--dataset.single_task={args.task}",
        f"--dataset.push_to_hub={str(args.push_to_hub).lower()}",
    ]
    if use_schema:
        cmd.insert(2, f"--schema_config={schema_config}")
        cmd.insert(3, f"--camera_config={camera_config}")
    else:
        cmd.extend([
            f"--robot.ros2.enable_base={str(args.enable_base).lower()}",
            f"--robot.ros2.enable_head={str(args.enable_head).lower()}",
            f"--robot.ros2.enable_lift={str(args.enable_lift).lower()}",
            f"--robot.ros2.odom_topic={args.odom_topic}",
            "--robot.ros2.base_action_mode=pose",
            "--robot.ros2.base_path_coordinate_mode=episode_local",
            "--robot.ros2.base_path_topic=/vla/base_path",
            "--robot.ros2.base_path_frame_id=odom",
        ])
    cmd.extend(arg for arg in args.extra_args if arg != "--")

    print("Run robot hardware before deployment:")
    print("  ros2 launch openarmx_lerobot wholebody_vla_record.launch.py")
    print("Keep VR teleop stopped during deployment:")
    print("  do not run wholebody_vr_teleop.launch.py")
    if use_schema:
        print("Using schema_config:")
        print(f"  {schema_config}")
        print("Using camera_config:")
        print(f"  {camera_config}")
        print("Base actions are chassis.kin_vx/kin_vy/kin_wz and publish directly to /cmd_vel.")
    else:
        print("Legacy pose/path base action mode selected; run base path tracking support first:")
        print("  ./src/openflex_vla/lerobot_scripts/start_vla_replay.sh")
    print("Executing:")
    print("  " + " ".join(cmd))

    return subprocess.call(cmd, env=_env_with_openflex_paths(workspace_root), cwd=workspace_root)


if __name__ == "__main__":
    raise SystemExit(main())
