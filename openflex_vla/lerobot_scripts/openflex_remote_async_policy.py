#!/usr/bin/env python3
"""OpenFlex client-side helpers for LeRobot remote async policy inference."""

from __future__ import annotations

import pickle  # nosec
import threading
import time
from dataclasses import dataclass
from queue import Queue
from typing import Any, Protocol

import torch

from lerobot.async_inference.helpers import RemotePolicyConfig, TimedObservation


@dataclass
class TimedRemoteAction:
    timestamp: float
    timestep: int
    action: torch.Tensor

    def get_timestamp(self) -> float:
        return self.timestamp

    def get_timestep(self) -> int:
        return self.timestep

    def get_action(self) -> torch.Tensor:
        return self.action


class RemoteTransport(Protocol):
    def send_observation(self, observation: TimedObservation) -> bool: ...
    def get_actions(self) -> list[Any]: ...


def _aggregate_function(name: str):
    if name == "weighted_average":
        return lambda old, new: 0.3 * old + 0.7 * new
    if name == "latest_only":
        return lambda old, new: new
    raise ValueError("aggregate_fn_name must be 'weighted_average' or 'latest_only'")


class RemoteActionQueue:
    def __init__(self, *, aggregate_fn_name: str = "weighted_average") -> None:
        self._aggregate_fn = _aggregate_function(aggregate_fn_name)
        self._queue: Queue[TimedRemoteAction] = Queue()
        self._lock = threading.Lock()
        self._latest_action = -1

    def mark_latest_action(self, timestep: int) -> None:
        with self._lock:
            self._latest_action = max(self._latest_action, int(timestep))

    def qsize(self) -> int:
        with self._lock:
            return self._queue.qsize()

    def pop(self) -> TimedRemoteAction | None:
        with self._lock:
            if self._queue.empty():
                return None
            action = self._queue.get_nowait()
            self._latest_action = max(self._latest_action, action.timestep)
            return action

    def merge(self, incoming_actions: list[Any]) -> None:
        future_queue: Queue[TimedRemoteAction] = Queue()
        with self._lock:
            current_actions = list(self._queue.queue)
            current = {action.get_timestep(): action.get_action() for action in current_actions}
            latest_action = self._latest_action

        incoming_steps = {int(action.get_timestep()) for action in incoming_actions}
        for old_action in current_actions:
            if old_action.get_timestep() > latest_action and old_action.get_timestep() not in incoming_steps:
                future_queue.put(old_action)

        for new_action in incoming_actions:
            timestep = int(new_action.get_timestep())
            if timestep <= latest_action:
                continue
            action_tensor = new_action.get_action()
            if timestep in current:
                action_tensor = self._aggregate_fn(current[timestep], action_tensor)
            future_queue.put(
                TimedRemoteAction(
                    timestamp=float(new_action.get_timestamp()),
                    timestep=timestep,
                    action=action_tensor,
                )
            )

        with self._lock:
            self._queue = future_queue


class GrpcRemotePolicyTransport:
    def __init__(
        self,
        *,
        server_address: str,
        policy_type: str,
        pretrained_name_or_path: str,
        lerobot_features: dict[str, Any],
        actions_per_chunk: int,
        policy_device: str,
        environment_dt: float,
        rename_map: dict[str, str] | None = None,
    ) -> None:
        import grpc
        from lerobot.transport import services_pb2, services_pb2_grpc  # type: ignore
        from lerobot.transport.utils import grpc_channel_options

        self._grpc = grpc
        self._services_pb2 = services_pb2
        self.channel = grpc.insecure_channel(
            server_address,
            grpc_channel_options(initial_backoff=f"{environment_dt:.4f}s"),
        )
        self.stub = services_pb2_grpc.AsyncInferenceStub(self.channel)
        self.stub.Ready(services_pb2.Empty())
        policy_config = RemotePolicyConfig(
            policy_type=policy_type,
            pretrained_name_or_path=pretrained_name_or_path,
            lerobot_features=lerobot_features,
            actions_per_chunk=actions_per_chunk,
            device=policy_device,
            rename_map=rename_map or {},
        )
        self.stub.SendPolicyInstructions(services_pb2.PolicySetup(data=pickle.dumps(policy_config)))

    def send_observation(self, observation: TimedObservation) -> bool:
        from lerobot.transport.utils import send_bytes_in_chunks

        try:
            payload = pickle.dumps(observation)
            iterator = send_bytes_in_chunks(
                payload,
                self._services_pb2.Observation,
                log_prefix="[OPENFLEX_CLIENT] Observation",
                silent=True,
            )
            self.stub.SendObservations(iterator)
            return True
        except self._grpc.RpcError:
            return False

    def get_actions(self) -> list[Any]:
        try:
            response = self.stub.GetActions(self._services_pb2.Empty())
        except self._grpc.RpcError:
            return []
        if len(response.data) == 0:
            return []
        return pickle.loads(response.data)  # nosec

    def close(self) -> None:
        self.channel.close()


class RemoteAsyncPolicyClient:
    def __init__(
        self,
        *,
        server_address: str,
        policy_type: str,
        pretrained_name_or_path: str,
        actions_per_chunk: int,
        chunk_size_threshold: float,
        aggregate_fn_name: str = "weighted_average",
        policy_device: str = "cuda",
        fps: int = 15,
        lerobot_features: dict[str, Any] | None = None,
        rename_map: dict[str, str] | None = None,
        transport: RemoteTransport | None = None,
    ) -> None:
        if not 0.0 <= chunk_size_threshold <= 1.0:
            raise ValueError("chunk_size_threshold must be between 0 and 1")
        if actions_per_chunk <= 0:
            raise ValueError("actions_per_chunk must be positive")
        self.actions_per_chunk = int(actions_per_chunk)
        self.chunk_size_threshold = float(chunk_size_threshold)
        self.queue = RemoteActionQueue(aggregate_fn_name=aggregate_fn_name)
        self._timestep = 0
        self._running = False
        self._receive_thread: threading.Thread | None = None
        self._refill_in_flight = False
        self._state_lock = threading.Lock()
        self.transport = transport or GrpcRemotePolicyTransport(
            server_address=server_address,
            policy_type=policy_type,
            pretrained_name_or_path=pretrained_name_or_path,
            lerobot_features=lerobot_features or {},
            actions_per_chunk=actions_per_chunk,
            policy_device=policy_device,
            environment_dt=1.0 / fps,
            rename_map=rename_map,
        )

    def ready_to_send_observation(self) -> bool:
        return self.queue.qsize() / self.actions_per_chunk <= self.chunk_size_threshold

    def _should_send_observation(self, must_go: bool) -> tuple[bool, bool]:
        queue_empty = self.queue.qsize() == 0
        if must_go or queue_empty:
            with self._state_lock:
                if self._refill_in_flight:
                    return False, False
                self._refill_in_flight = True
            return True, True
        if not self.ready_to_send_observation():
            return False, False
        with self._state_lock:
            if self._refill_in_flight:
                return False, False
            self._refill_in_flight = True
        return True, True

    def start(self) -> None:
        if self._receive_thread is not None and self._receive_thread.is_alive():
            return
        self._running = True
        self._receive_thread = threading.Thread(
            target=self._receive_loop,
            name="openflex_remote_async_policy_receive",
            daemon=True,
        )
        self._receive_thread.start()

    def _receive_loop(self) -> None:
        while self._running:
            self.receive_actions()

    def maybe_send_observation(
        self,
        observation: dict[str, Any],
        *,
        task: str | None,
        timestep: int | None = None,
        must_go: bool = False,
    ) -> bool:
        should_send, force_processing = self._should_send_observation(must_go)
        if not should_send:
            return False
        raw_observation = dict(observation)
        raw_observation["task"] = task or ""
        obs = TimedObservation(
            timestamp=time.time(),
            timestep=self._timestep if timestep is None else int(timestep),
            observation=raw_observation,
            must_go=force_processing,
        )
        sent = self.transport.send_observation(obs)
        if not sent and not must_go:
            with self._state_lock:
                self._refill_in_flight = False
        return sent

    def receive_actions(self) -> int:
        actions = self.transport.get_actions()
        if not actions:
            return 0
        self.queue.merge(actions)
        with self._state_lock:
            self._refill_in_flight = False
        return len(actions)

    def next_action(self) -> torch.Tensor | None:
        remote_action = self.queue.pop()
        if remote_action is None:
            return None
        self._timestep = max(self._timestep, remote_action.timestep + 1)
        return remote_action.action

    def close(self) -> None:
        self._running = False
        close = getattr(self.transport, "close", None)
        if callable(close):
            close()
        if self._receive_thread is not None:
            self._receive_thread.join(timeout=1.0)
            self._receive_thread = None
