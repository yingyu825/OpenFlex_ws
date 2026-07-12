#!/usr/bin/env python3
"""Tests for OpenFlex PI05 async policy server helpers."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import torch


def _load_module():
    path = Path(__file__).with_name("lerobot_async_policy_server_openflex_pi05.py")
    spec = importlib.util.spec_from_file_location("openflex_pi05_async_server_under_test", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_rtc_chunk_predictor_passes_delay_and_leftover_to_policy() -> None:
    module = _load_module()

    class _Policy:
        def __init__(self) -> None:
            self.calls = []

        def predict_action_chunk(self, observation, **kwargs):
            self.calls.append((observation, kwargs))
            return torch.tensor([[[1.0], [2.0], [3.0]]])

    postprocessed = []

    def _postprocessor(action):
        postprocessed.append(action.clone())
        return action + 10.0

    policy = _Policy()
    predictor = module.RTCChunkPredictor(
        policy=policy,
        postprocessor=_postprocessor,
        actions_per_chunk=2,
        fps=10,
        rtc_enabled=True,
    )
    predictor.update_leftover(torch.tensor([[7.0], [8.0]]), action_index=1)
    predictor.record_latency(0.19)

    actions, original = predictor.predict({"obs": "value"})

    assert len(actions) == 2
    assert torch.allclose(actions[0], torch.tensor([[11.0]]))
    assert torch.allclose(actions[1], torch.tensor([[12.0]]))
    assert torch.allclose(original, torch.tensor([[1.0], [2.0]]))
    assert policy.calls[0][1]["inference_delay"] == 2
    assert torch.allclose(policy.calls[0][1]["prev_chunk_left_over"], torch.tensor([[8.0]]))
    assert len(postprocessed) == 2


def test_rtc_chunk_predictor_omits_rtc_kwargs_when_disabled() -> None:
    module = _load_module()

    class _Policy:
        def __init__(self) -> None:
            self.kwargs = None

        def predict_action_chunk(self, observation, **kwargs):
            self.kwargs = kwargs
            return torch.tensor([[[1.0], [2.0]]])

    policy = _Policy()
    predictor = module.RTCChunkPredictor(
        policy=policy,
        postprocessor=lambda action: action,
        actions_per_chunk=1,
        fps=10,
        rtc_enabled=False,
    )

    predictor.update_leftover(torch.tensor([[7.0]]), action_index=0)
    predictor.record_latency(0.2)
    predictor.predict({"obs": "value"})

    assert policy.kwargs == {}


if __name__ == "__main__":
    test_rtc_chunk_predictor_passes_delay_and_leftover_to_policy()
    test_rtc_chunk_predictor_omits_rtc_kwargs_when_disabled()
