#!/usr/bin/env python3
"""Tests for PI05 inference wrapper remote async command construction."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace


OPENFLEX_VLA_DIR = Path(__file__).resolve().parents[1]
WRAPPER_PATH = OPENFLEX_VLA_DIR / "lerobot_scripts" / "lerobot-infer-openflex-pi05.py"


def _load_wrapper():
    spec = importlib.util.spec_from_file_location("pi05_infer_wrapper_under_test", WRAPPER_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_remote_async_command_omits_local_policy_path_and_forwards_async_options() -> None:
    wrapper = _load_wrapper()
    args = SimpleNamespace(
        odom_topic="/fastlio2/lio_odom",
        num_episodes=1,
        fps=15,
        episode_time_s=30.0,
        task="task",
        push_to_hub=False,
        display_data=False,
        display_ip=None,
        display_port=None,
        async_server_address="127.0.0.1:8080",
        async_policy_device="cuda",
        async_actions_per_chunk=50,
        async_chunk_size_threshold=0.5,
        async_aggregate_fn="weighted_average",
        extra_args=["--", "--policy.device=cuda", "--dataset.streaming_encoding=true"],
    )

    cmd = wrapper._build_record_command(
        lerobot_python="/env/bin/python",
        record_script=Path("/tmp/recorder.py"),
        schema_config=Path("/tmp/schema.yaml"),
        camera_config=Path("/tmp/cameras.yaml"),
        model_path=Path("/tmp/model"),
        dataset_repo_id="local/eval",
        args=args,
    )

    assert "--policy.path=/tmp/model" not in cmd
    assert "--openflex_async_policy_server=127.0.0.1:8080" in cmd
    assert "--openflex_async_policy_type=pi05" in cmd
    assert "--openflex_async_policy_path=/tmp/model" in cmd
    assert "--openflex_async_policy_device=cuda" in cmd
    assert "--openflex_async_actions_per_chunk=50" in cmd
    assert "--openflex_async_chunk_size_threshold=0.5" in cmd
    assert "--openflex_async_aggregate_fn=weighted_average" in cmd
    assert "--policy.device=cuda" not in cmd
    assert "--dataset.streaming_encoding=true" in cmd


def test_local_pi05_command_keeps_policy_path_when_remote_async_is_disabled() -> None:
    wrapper = _load_wrapper()
    args = SimpleNamespace(
        odom_topic="/fastlio2/lio_odom",
        num_episodes=1,
        fps=15,
        episode_time_s=30.0,
        task="task",
        push_to_hub=False,
        display_data=False,
        display_ip=None,
        display_port=None,
        async_server_address=None,
        async_policy_device="cuda",
        async_actions_per_chunk=50,
        async_chunk_size_threshold=0.5,
        async_aggregate_fn="weighted_average",
        extra_args=[],
    )

    cmd = wrapper._build_record_command(
        lerobot_python="/env/bin/python",
        record_script=Path("/tmp/recorder.py"),
        schema_config=Path("/tmp/schema.yaml"),
        camera_config=Path("/tmp/cameras.yaml"),
        model_path=Path("/tmp/model"),
        dataset_repo_id="local/eval",
        args=args,
    )

    assert "--policy.path=/tmp/model" in cmd
    assert not any(item.startswith("--openflex_async_") for item in cmd)


if __name__ == "__main__":
    test_remote_async_command_omits_local_policy_path_and_forwards_async_options()
    test_local_pi05_command_keeps_policy_path_when_remote_async_is_disabled()
