#!/usr/bin/env python3
"""Smoke tests for OpenFlex recorder timing helpers."""

from __future__ import annotations

import importlib.util
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import torch


def _load_module():
    path = Path(__file__).with_name("lerobot_record_openflex.py")
    spec = importlib.util.spec_from_file_location("lerobot_record_openflex_under_test", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _assert_raises_value_error(match: str, fn, *args, **kwargs) -> None:
    try:
        fn(*args, **kwargs)
    except ValueError as exc:
        assert match in str(exc)
    else:
        raise AssertionError(f"Expected ValueError containing {match!r}")


def test_format_record_timing_line() -> None:
    module = _load_module()
    stages = {
        "get_obs": 0.010,
        "obs_proc": 0.002,
        "build_obs": 0.003,
        "predict": 0.200,
        "action_proc": 0.004,
        "send": 0.005,
        "build_action": 0.006,
        "add_frame": 0.007,
    }

    line = module._format_record_timing_line(
        loop_index=3,
        phase_label="REC",
        total_s=0.250,
        stage_s=stages,
    )

    assert line.startswith("[TIMING] phase=REC loop=3 total=250.0ms hz=4.0")
    assert "get_obs=10.0ms" in line
    assert "predict=200.0ms" in line
    assert "add_frame=7.0ms" in line


def test_record_timing_enabled_env(monkeypatch) -> None:
    module = _load_module()

    monkeypatch.delenv("OPENFLEX_RECORD_TIMING", raising=False)
    assert module._env_bool("OPENFLEX_RECORD_TIMING", False) is False

    monkeypatch.setenv("OPENFLEX_RECORD_TIMING", "1")
    assert module._env_bool("OPENFLEX_RECORD_TIMING", False) is True

    monkeypatch.setenv("OPENFLEX_RECORD_TIMING", "false")
    assert module._env_bool("OPENFLEX_RECORD_TIMING", True) is False


def test_extract_global_config_args_keeps_openflex_async_options_for_record_config() -> None:
    module = _load_module()
    argv = [
        "recorder.py",
        "--schema_config=/tmp/schema.yaml",
        "--openflex_async_policy_server=127.0.0.1:8080",
        "--openflex_async_policy_type=pi05",
        "--openflex_async_policy_path=/tmp/model",
        "--openflex_async_policy_device=cuda",
        "--openflex_async_actions_per_chunk=50",
        "--openflex_async_chunk_size_threshold=0.5",
        "--openflex_async_aggregate_fn=weighted_average",
        "--dataset.repo_id=local/eval",
    ]

    schema_config, camera_config = module._extract_global_config_args(argv)

    assert schema_config == "/tmp/schema.yaml"
    assert camera_config is None
    assert argv == [
        "recorder.py",
        "--openflex_async_policy_server=127.0.0.1:8080",
        "--openflex_async_policy_type=pi05",
        "--openflex_async_policy_path=/tmp/model",
        "--openflex_async_policy_device=cuda",
        "--openflex_async_actions_per_chunk=50",
        "--openflex_async_chunk_size_threshold=0.5",
        "--openflex_async_aggregate_fn=weighted_average",
        "--dataset.repo_id=local/eval",
    ]


def test_openflex_record_config_allows_remote_async_without_local_policy_or_teleop() -> None:
    module = _load_module()

    cfg = module.OpenFlexRecordConfig(
        robot=SimpleNamespace(),
        dataset=module.upstream.DatasetRecordConfig(
            repo_id="local/eval",
            single_task="task",
        ),
        openflex_async_policy_server="127.0.0.1:8080",
        openflex_async_policy_type="pi05",
        openflex_async_policy_path="/tmp/model",
    )

    assert cfg.policy is None
    assert cfg.teleop is None
    assert cfg.openflex_async_policy_server == "127.0.0.1:8080"


def test_openflex_record_config_requires_complete_remote_async_options() -> None:
    module = _load_module()

    _assert_raises_value_error(
        "openflex_async_policy_path",
        module.OpenFlexRecordConfig,
        robot=SimpleNamespace(),
        dataset=module.upstream.DatasetRecordConfig(
            repo_id="local/eval",
            single_task="task",
        ),
        openflex_async_policy_server="127.0.0.1:8080",
        openflex_async_policy_type="pi05",
    )


def test_should_log_record_timing_for_slow_loop() -> None:
    module = _load_module()

    assert module._should_log_record_timing(
        loop_index=51,
        trace_loops=20,
        interval_s=1.0,
        now_t=10.2,
        last_log_t=10.0,
        is_slow=True,
    ) is True

    assert module._should_log_record_timing(
        loop_index=51,
        trace_loops=20,
        interval_s=1.0,
        now_t=10.2,
        last_log_t=10.0,
        is_slow=False,
    ) is False


def test_format_predict_timing_line_with_queue_info() -> None:
    module = _load_module()
    stages = {
        "prepare_observation": 0.004,
        "preprocessor": 0.006,
        "select_action": 0.380,
        "postprocessor": 0.002,
    }
    queue_info = {
        "queue_before": 0,
        "refill": True,
        "chunk_s": 0.376,
        "queue_after_refill": 50,
        "queue_after": 49,
    }

    line = module._format_predict_timing_line(
        loop_index=51,
        phase_label="REC",
        total_s=0.392,
        stage_s=stages,
        queue_info=queue_info,
    )

    assert line.startswith("[PI05_PREDICT_TIMING] phase=REC loop=51 total=392.0ms")
    assert "prepare_observation=4.0ms" in line
    assert "select_action=380.0ms" in line
    assert "queue_before=0" in line
    assert "refill=true" in line
    assert "chunk=376.0ms" in line
    assert "queue_after_refill=50" in line
    assert "queue_after=49" in line


def test_should_log_predict_timing_for_low_interference_events() -> None:
    module = _load_module()

    assert module._should_log_predict_timing(
        loop_index=2,
        trace_loops=5,
        is_slow=False,
        queue_refill=False,
    ) is True

    assert module._should_log_predict_timing(
        loop_index=51,
        trace_loops=5,
        is_slow=False,
        queue_refill=True,
    ) is True

    assert module._should_log_predict_timing(
        loop_index=52,
        trace_loops=5,
        is_slow=True,
        queue_refill=False,
    ) is True

    assert module._should_log_predict_timing(
        loop_index=52,
        trace_loops=5,
        is_slow=False,
        queue_refill=False,
    ) is False


def test_predict_action_with_timing_records_stages_and_queue_info() -> None:
    module = _load_module()

    class _Pipeline:
        def __call__(self, value):
            return value

    class _Policy:
        config = SimpleNamespace(device="cpu", use_amp=False)

        def __init__(self) -> None:
            self._openflex_last_queue_timing = None

        def select_action(self, observation):
            self._openflex_last_queue_timing = {
                "queue_before": 0,
                "refill": True,
                "chunk_s": 0.001,
                "queue_after_refill": 2,
                "queue_after": 1,
            }
            return torch.zeros((1, 2))

    action, timing = module._predict_action_with_timing(
        observation={"observation.state": torch.zeros(2).numpy()},
        policy=_Policy(),
        device=torch.device("cpu"),
        preprocessor=_Pipeline(),
        postprocessor=_Pipeline(),
        use_amp=False,
        task=None,
        robot_type=None,
    )

    assert tuple(action.shape) == (1, 2)
    assert timing["total_s"] >= 0.0
    assert set(timing["stage_s"]) == {
        "prepare_observation",
        "preprocessor",
        "select_action",
        "postprocessor",
    }
    assert timing["queue_info"]["refill"] is True
    assert timing["queue_info"]["queue_after"] == 1


def test_async_chunked_policy_runner_swaps_ready_chunk_after_horizon() -> None:
    module = _load_module()

    class _Policy:
        def __init__(self) -> None:
            self.calls = 0

        def predict_action_chunk(self, observation):
            self.calls += 1
            base = 100 * self.calls
            return torch.tensor([[[base + i, base + i + 0.5] for i in range(5)]], dtype=torch.float32)

    class _Postprocessor:
        def __call__(self, action):
            return action + 1000

    runner = module.AsyncChunkedPolicyRunner(
        policy=_Policy(),
        postprocessor=_Postprocessor(),
        execute_horizon=3,
        chunk_size=5,
    )

    first = runner.predict_initial({"obs": "initial"})
    assert first.tolist() == [[1100.0, 1100.5]]

    assert runner.start_async_refill({"obs": "next"}) is True
    assert runner.start_async_refill({"obs": "ignored"}) is False

    deadline = time.time() + 1.0
    while runner.is_predicting:
        assert time.time() < deadline
        time.sleep(0.01)

    assert runner.next_action().tolist() == [[1101.0, 1101.5]]
    assert runner.next_action().tolist() == [[1102.0, 1102.5]]

    swapped = runner.swap_if_ready()
    assert swapped is True
    assert runner.next_action().tolist() == [[1200.0, 1200.5]]

    runner.shutdown()


def test_async_chunked_policy_runner_keeps_old_chunk_when_refill_is_late() -> None:
    module = _load_module()
    release = threading.Event()

    class _Policy:
        def __init__(self) -> None:
            self.calls = 0

        def predict_action_chunk(self, observation):
            self.calls += 1
            base = 10 * self.calls
            if self.calls == 2:
                release.wait(timeout=1.0)
            return torch.tensor([[[base + i] for i in range(5)]], dtype=torch.float32)

    runner = module.AsyncChunkedPolicyRunner(
        policy=_Policy(),
        postprocessor=lambda action: action,
        execute_horizon=3,
        chunk_size=5,
    )

    assert runner.predict_initial({}).tolist() == [[10.0]]
    assert runner.start_async_refill({}) is True
    assert runner.next_action().tolist() == [[11.0]]
    assert runner.next_action().tolist() == [[12.0]]
    assert runner.swap_if_ready() is False
    assert runner.next_action().tolist() == [[13.0]]

    release.set()
    runner.shutdown()


def test_async_chunked_policy_runner_does_not_overwrite_ready_next_buffer() -> None:
    module = _load_module()

    class _Policy:
        def __init__(self) -> None:
            self.calls = 0

        def predict_action_chunk(self, observation):
            self.calls += 1
            base = 10 * self.calls
            return torch.tensor([[[base + i] for i in range(3)]], dtype=torch.float32)

    policy = _Policy()
    runner = module.AsyncChunkedPolicyRunner(
        policy=policy,
        postprocessor=lambda action: action,
        execute_horizon=2,
        chunk_size=3,
    )

    assert runner.predict_initial({}).tolist() == [[10.0]]
    assert runner.start_async_refill({"obs": "next"}) is True

    deadline = time.time() + 1.0
    while runner.queue_info()["is_predicting"]:
        assert time.time() < deadline
        time.sleep(0.01)

    assert runner.queue_info()["has_next"] is True
    assert runner.start_async_refill({"obs": "must_not_overwrite"}) is False
    assert policy.calls == 2

    assert runner.next_action().tolist() == [[11.0]]
    assert runner.swap_if_ready() is True
    assert runner.next_action().tolist() == [[20.0]]

    runner.shutdown()


def test_async_chunked_policy_runner_waits_for_late_refill_when_active_exhausts() -> None:
    module = _load_module()
    release = threading.Event()

    class _Policy:
        def __init__(self) -> None:
            self.calls = 0

        def predict_action_chunk(self, observation):
            self.calls += 1
            base = 10 * self.calls
            if self.calls == 2:
                release.wait(timeout=1.0)
            return torch.tensor([[[base + i] for i in range(2)]], dtype=torch.float32)

    runner = module.AsyncChunkedPolicyRunner(
        policy=_Policy(),
        postprocessor=lambda action: action,
        execute_horizon=1,
        chunk_size=2,
    )

    assert runner.predict_initial({}).tolist() == [[10.0]]
    assert runner.start_async_refill({}) is True
    assert runner.next_action().tolist() == [[11.0]]
    assert runner.active_exhausted() is True
    assert runner.swap_if_ready() is False

    release.set()
    assert runner.wait_for_refill(timeout=1.0) is True
    assert runner.swap_if_ready() is True
    assert runner.next_action().tolist() == [[20.0]]

    runner.shutdown()


def test_async_chunked_policy_runner_needs_refill_only_when_next_slot_is_empty() -> None:
    module = _load_module()
    release = threading.Event()

    class _Policy:
        def __init__(self) -> None:
            self.calls = 0

        def predict_action_chunk(self, observation):
            self.calls += 1
            if self.calls == 2:
                release.wait(timeout=1.0)
            return torch.zeros((1, 3, 1), dtype=torch.float32)

    runner = module.AsyncChunkedPolicyRunner(
        policy=_Policy(),
        postprocessor=lambda action: action,
        execute_horizon=2,
        chunk_size=3,
    )

    runner.predict_initial({})
    assert runner.needs_refill() is True

    assert runner.start_async_refill({}) is True
    assert runner.needs_refill() is False

    release.set()
    assert runner.wait_for_refill(timeout=1.0) is True
    assert runner.needs_refill() is False

    assert runner.swap_if_ready() is True
    assert runner.needs_refill() is True

    runner.shutdown()


if __name__ == "__main__":
    test_format_record_timing_line()

    class _MonkeyPatch:
        def setenv(self, key: str, value: str) -> None:
            import os
            os.environ[key] = value

        def delenv(self, key: str, raising: bool = True) -> None:
            import os
            if key in os.environ:
                del os.environ[key]
            elif raising:
                raise KeyError(key)

    test_record_timing_enabled_env(_MonkeyPatch())
    test_should_log_record_timing_for_slow_loop()
    test_format_predict_timing_line_with_queue_info()
    test_should_log_predict_timing_for_low_interference_events()
    test_predict_action_with_timing_records_stages_and_queue_info()
    test_async_chunked_policy_runner_swaps_ready_chunk_after_horizon()
    test_async_chunked_policy_runner_keeps_old_chunk_when_refill_is_late()
    test_async_chunked_policy_runner_does_not_overwrite_ready_next_buffer()
    test_async_chunked_policy_runner_waits_for_late_refill_when_active_exhausts()
    test_async_chunked_policy_runner_needs_refill_only_when_next_slot_is_empty()
    print("ok")
