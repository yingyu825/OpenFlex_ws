#!/usr/bin/env python3
"""Tests for OpenFlex remote async policy client helpers."""

from __future__ import annotations

import importlib.util
import sys
import threading
import time
from pathlib import Path

import torch


def _load_module():
    path = Path(__file__).with_name("openflex_remote_async_policy.py")
    spec = importlib.util.spec_from_file_location("openflex_remote_async_policy_under_test", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def test_remote_action_queue_aggregates_overlapping_steps_with_weighted_average() -> None:
    module = _load_module()
    queue = module.RemoteActionQueue(aggregate_fn_name="weighted_average")
    queue.merge(
        [
            module.TimedRemoteAction(0.0, 1, torch.tensor([1.0, 10.0])),
            module.TimedRemoteAction(0.0, 2, torch.tensor([2.0, 20.0])),
        ]
    )
    queue.mark_latest_action(0)

    queue.merge(
        [
            module.TimedRemoteAction(0.1, 2, torch.tensor([4.0, 40.0])),
            module.TimedRemoteAction(0.1, 3, torch.tensor([6.0, 60.0])),
        ]
    )

    first = queue.pop()
    second = queue.pop()
    third = queue.pop()

    assert first is not None
    assert first.timestep == 1
    assert torch.allclose(first.action, torch.tensor([1.0, 10.0]))
    assert second is not None
    assert second.timestep == 2
    assert torch.allclose(second.action, torch.tensor([3.4, 34.0]))
    assert third is not None
    assert third.timestep == 3
    assert torch.allclose(third.action, torch.tensor([6.0, 60.0]))


def test_remote_policy_client_sends_observation_when_queue_ratio_is_below_threshold() -> None:
    module = _load_module()

    class _Transport:
        def __init__(self) -> None:
            self.sent = []
            self.pending_actions = []

        def send_observation(self, observation) -> bool:
            self.sent.append(observation)
            return True

        def get_actions(self):
            actions = self.pending_actions
            self.pending_actions = []
            return actions

    transport = _Transport()
    client = module.RemoteAsyncPolicyClient(
        server_address="127.0.0.1:8080",
        policy_type="pi05",
        pretrained_name_or_path="/tmp/model",
        actions_per_chunk=4,
        chunk_size_threshold=0.5,
        transport=transport,
    )
    client.queue.merge(
        [
            module.TimedRemoteAction(0.0, 1, torch.tensor([1.0])),
            module.TimedRemoteAction(0.0, 2, torch.tensor([2.0])),
        ]
    )

    sent = client.maybe_send_observation({"observation.state": torch.zeros(1)}, task="task", timestep=0)

    assert sent is True
    assert len(transport.sent) == 1
    assert transport.sent[0].observation["task"] == "task"
    assert transport.sent[0].must_go is True


def test_remote_policy_client_does_not_send_observation_when_queue_is_above_threshold() -> None:
    module = _load_module()

    class _Transport:
        def __init__(self) -> None:
            self.sent = []
            self.pending_actions = []
            self.pending_actions = []

        def send_observation(self, observation) -> bool:
            self.sent.append(observation)
            return True

        def get_actions(self):
            actions = self.pending_actions
            self.pending_actions = []
            return actions

    transport = _Transport()
    client = module.RemoteAsyncPolicyClient(
        server_address="127.0.0.1:8080",
        policy_type="pi05",
        pretrained_name_or_path="/tmp/model",
        actions_per_chunk=4,
        chunk_size_threshold=0.5,
        transport=transport,
    )
    client.queue.merge(
        [
            module.TimedRemoteAction(0.0, 1, torch.tensor([1.0])),
            module.TimedRemoteAction(0.0, 2, torch.tensor([2.0])),
            module.TimedRemoteAction(0.0, 3, torch.tensor([3.0])),
        ]
    )

    sent = client.maybe_send_observation({"observation.state": torch.zeros(1)}, task="task", timestep=0)

    assert sent is False
    assert transport.sent == []


def test_remote_policy_client_sends_one_forced_refill_until_actions_arrive() -> None:
    module = _load_module()

    class _Transport:
        def __init__(self) -> None:
            self.sent = []

        def send_observation(self, observation) -> bool:
            self.sent.append(observation)
            return True

        def get_actions(self):
            actions = self.pending_actions
            self.pending_actions = []
            return actions

    transport = _Transport()
    client = module.RemoteAsyncPolicyClient(
        server_address="127.0.0.1:8080",
        policy_type="pi05",
        pretrained_name_or_path="/tmp/model",
        actions_per_chunk=4,
        chunk_size_threshold=0.75,
        transport=transport,
    )
    client.queue.merge(
        [
            module.TimedRemoteAction(0.0, 10, torch.tensor([10.0])),
            module.TimedRemoteAction(0.0, 11, torch.tensor([11.0])),
            module.TimedRemoteAction(0.0, 12, torch.tensor([12.0])),
        ]
    )

    assert client.maybe_send_observation({"observation.state": torch.zeros(1)}, task="task", timestep=10)
    assert not client.maybe_send_observation({"observation.state": torch.zeros(1)}, task="task", timestep=11)
    assert len(transport.sent) == 1
    assert transport.sent[0].must_go is True

    transport.pending_actions = [
        module.TimedRemoteAction(0.1, 13, torch.tensor([13.0])),
        module.TimedRemoteAction(0.1, 14, torch.tensor([14.0])),
    ]
    assert client.receive_actions() == 2

    client.next_action()
    client.next_action()
    assert client.maybe_send_observation({"observation.state": torch.zeros(1)}, task="task", timestep=12)
    assert len(transport.sent) == 2


def test_remote_policy_client_background_receiver_merges_actions() -> None:
    module = _load_module()

    class _Transport:
        def __init__(self) -> None:
            self.calls = 0

        def send_observation(self, observation) -> bool:
            return True

        def get_actions(self):
            self.calls += 1
            if self.calls == 1:
                return [module.TimedRemoteAction(0.0, 0, torch.tensor([42.0]))]
            time.sleep(0.01)
            return []

    transport = _Transport()
    client = module.RemoteAsyncPolicyClient(
        server_address="127.0.0.1:8080",
        policy_type="pi05",
        pretrained_name_or_path="/tmp/model",
        actions_per_chunk=4,
        chunk_size_threshold=0.5,
        transport=transport,
    )

    client.start()
    deadline = time.time() + 1.0
    action = None
    while time.time() < deadline:
        action = client.next_action()
        if action is not None:
            break
        time.sleep(0.01)
    client.close()

    assert action is not None
    assert torch.allclose(action, torch.tensor([42.0]))


def test_remote_policy_client_next_action_does_not_block_on_slow_transport() -> None:
    module = _load_module()

    class _Transport:
        def __init__(self) -> None:
            self.entered = threading.Event()
            self.release = threading.Event()

        def send_observation(self, observation) -> bool:
            return True

        def get_actions(self):
            self.entered.set()
            self.release.wait(timeout=1.0)
            return []

    transport = _Transport()
    client = module.RemoteAsyncPolicyClient(
        server_address="127.0.0.1:8080",
        policy_type="pi05",
        pretrained_name_or_path="/tmp/model",
        actions_per_chunk=4,
        chunk_size_threshold=0.5,
        transport=transport,
    )

    client.start()
    assert transport.entered.wait(timeout=1.0)

    started = time.perf_counter()
    assert client.next_action() is None
    elapsed = time.perf_counter() - started

    transport.release.set()
    client.close()

    assert elapsed < 0.05


if __name__ == "__main__":
    test_remote_action_queue_aggregates_overlapping_steps_with_weighted_average()
    test_remote_policy_client_sends_observation_when_queue_ratio_is_below_threshold()
    test_remote_policy_client_does_not_send_observation_when_queue_is_above_threshold()
    test_remote_policy_client_sends_one_forced_refill_until_actions_arrive()
    test_remote_policy_client_background_receiver_merges_actions()
    test_remote_policy_client_next_action_does_not_block_on_slow_transport()
