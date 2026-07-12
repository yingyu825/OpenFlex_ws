#!/usr/bin/env python3
"""OpenFlex PI05 policy server with LeRobot async transport and RTC support."""

from __future__ import annotations

import math
import pickle  # nosec
import sys
import time
import argparse
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import torch
from lerobot.async_inference.helpers import Observation, TimedAction, TimedObservation, raw_observation_to_observation
from lerobot.configs.types import RTCAttentionSchedule
from lerobot.policies.factory import get_policy_class, make_pre_post_processors
from lerobot.policies.rtc.configuration_rtc import RTCConfig

try:
    from lerobot.async_inference.policy_server import PolicyServer
    from lerobot.transport import services_pb2, services_pb2_grpc  # type: ignore
except ModuleNotFoundError:
    PolicyServer = object  # type: ignore[assignment,misc]
    services_pb2 = None  # type: ignore[assignment]
    services_pb2_grpc = None  # type: ignore[assignment]


def ensure_openflex_python_paths() -> None:
    openflex_vla_src = Path(__file__).resolve().parents[1]
    for path in (
        openflex_vla_src / "lerobot_robot_openflex_follower_ros2",
        openflex_vla_src / "lerobot_teleoperator_openflex_leader_ros2",
        openflex_vla_src / "openarmx_lerobot",
    ):
        text = str(path)
        if text not in sys.path:
            sys.path.insert(0, text)


@dataclass
class OpenFlexPI05PolicyServerConfig:
    host: str = "localhost"
    port: int = 8080
    fps: int = 30
    inference_latency: float = 1.0 / 30.0
    obs_queue_timeout: float = 2.0
    rtc: RTCConfig = field(
        default_factory=lambda: RTCConfig(
            enabled=False,
            execution_horizon=10,
            max_guidance_weight=1.0,
            prefix_attention_schedule=RTCAttentionSchedule.EXP,
        )
    )

    @property
    def environment_dt(self) -> float:
        return 1.0 / self.fps


class RTCChunkPredictor:
    def __init__(
        self,
        *,
        policy: Any,
        postprocessor: Any,
        actions_per_chunk: int,
        fps: float,
        rtc_enabled: bool,
    ) -> None:
        self.policy = policy
        self.postprocessor = postprocessor
        self.actions_per_chunk = max(1, int(actions_per_chunk))
        self.environment_dt = 1.0 / float(fps)
        self.rtc_enabled = bool(rtc_enabled)
        self._prev_original_chunk: torch.Tensor | None = None
        self._action_index = 0
        self._max_latency_s = 0.0

    def record_latency(self, latency_s: float) -> None:
        self._max_latency_s = max(self._max_latency_s, float(latency_s))

    def update_leftover(self, original_actions: torch.Tensor, *, action_index: int) -> None:
        self._prev_original_chunk = original_actions.detach().clone()
        self._action_index = max(0, int(action_index))

    def _prev_chunk_left_over(self) -> torch.Tensor | None:
        if self._prev_original_chunk is None:
            return None
        if self._action_index >= len(self._prev_original_chunk):
            return None
        return self._prev_original_chunk[self._action_index :]

    def _inference_delay(self) -> int:
        return max(0, int(math.ceil(self._max_latency_s / self.environment_dt)))

    def predict(self, observation: dict[str, Any]) -> tuple[list[torch.Tensor], torch.Tensor]:
        kwargs: dict[str, Any] = {}
        if self.rtc_enabled:
            kwargs["inference_delay"] = self._inference_delay()
            kwargs["prev_chunk_left_over"] = self._prev_chunk_left_over()
        action_tensor = self.policy.predict_action_chunk(observation, **kwargs)
        if action_tensor.ndim != 3:
            action_tensor = action_tensor.unsqueeze(0)
        action_tensor = action_tensor[:, : self.actions_per_chunk, :]
        original_actions = action_tensor.squeeze(0).detach().clone()
        processed_actions: list[torch.Tensor] = []
        for index in range(action_tensor.shape[1]):
            processed_actions.append(self.postprocessor(action_tensor[:, index, :]).detach().cpu())
        self.update_leftover(original_actions, action_index=0)
        return processed_actions, original_actions


class OpenFlexPI05PolicyServer(PolicyServer):
    def __init__(self, config: OpenFlexPI05PolicyServerConfig):
        super().__init__(config)
        self.rtc_config = config.rtc
        self._chunk_predictor: RTCChunkPredictor | None = None

    def SendPolicyInstructions(self, request, context):  # noqa: N802
        if not self.running:
            self.logger.warning("Server is not running. Ignoring policy instructions.")
            return services_pb2.Empty()

        from lerobot.async_inference.helpers import RemotePolicyConfig

        policy_specs = pickle.loads(request.data)  # nosec
        if not isinstance(policy_specs, RemotePolicyConfig):
            raise TypeError(f"Policy specs must be a RemotePolicyConfig. Got {type(policy_specs)}")
        if policy_specs.policy_type != "pi05":
            raise ValueError("OpenFlex PI05 async server only supports policy_type='pi05'")

        self.device = policy_specs.device
        self.policy_type = policy_specs.policy_type
        self.lerobot_features = policy_specs.lerobot_features
        self.actions_per_chunk = policy_specs.actions_per_chunk

        policy_class = get_policy_class(self.policy_type)
        self.policy = policy_class.from_pretrained(
            policy_specs.pretrained_name_or_path,
            cli_overrides=[f"--device={self.device}"],
        )
        self.policy.config.device = self.device
        self.policy.config.rtc_config = self.rtc_config
        self.policy.to(self.device)
        init_rtc = getattr(self.policy, "init_rtc_processor", None)
        if callable(init_rtc):
            init_rtc()

        device_override = {"device": self.device}
        self.preprocessor, self.postprocessor = make_pre_post_processors(
            self.policy.config,
            pretrained_path=policy_specs.pretrained_name_or_path,
            preprocessor_overrides={
                "device_processor": device_override,
                "rename_observations_processor": {"rename_map": policy_specs.rename_map},
            },
            postprocessor_overrides={"device_processor": device_override},
        )
        self._chunk_predictor = RTCChunkPredictor(
            policy=self.policy,
            postprocessor=self.postprocessor,
            actions_per_chunk=self.actions_per_chunk,
            fps=self.config.fps,
            rtc_enabled=self.rtc_config.enabled,
        )
        self.logger.info(
            "OpenFlex PI05 policy loaded on %s, rtc_enabled=%s, actions_per_chunk=%s",
            self.device,
            self.rtc_config.enabled,
            self.actions_per_chunk,
        )
        return services_pb2.Empty()

    def _predict_action_chunk(self, observation_t: TimedObservation) -> list[TimedAction]:
        if self._chunk_predictor is None:
            raise RuntimeError("Policy instructions were not received before action request")

        start_prepare = time.perf_counter()
        observation: Observation = raw_observation_to_observation(
            observation_t.get_observation(),
            self.lerobot_features,
            self.policy_image_features,
        )
        observation = self.preprocessor(observation)
        self.last_processed_obs = observation_t

        start_inference = time.perf_counter()
        processed_actions, original_actions = self._chunk_predictor.predict(observation)
        latency_s = time.perf_counter() - start_inference
        self._chunk_predictor.record_latency(latency_s)

        action_chunk = self._time_action_chunk(
            observation_t.get_timestamp(),
            processed_actions,
            observation_t.get_timestep(),
        )
        self._chunk_predictor.update_leftover(original_actions, action_index=0)
        self.logger.info(
            "Observation %s | OpenFlex PI05 async total=%.2fms inference=%.2fms rtc=%s",
            observation_t.get_timestep(),
            (time.perf_counter() - start_prepare) * 1000.0,
            latency_s * 1000.0,
            self.rtc_config.enabled,
        )
        return action_chunk


def serve(cfg: OpenFlexPI05PolicyServerConfig):
    from concurrent import futures

    import grpc

    if services_pb2_grpc is None:
        raise RuntimeError("grpc is required to run the OpenFlex PI05 policy server")

    ensure_openflex_python_paths()
    import lerobot_record_openflex_pi05_compat  # noqa: F401

    policy_server = OpenFlexPI05PolicyServer(cfg)
    grpc_server = grpc.server(futures.ThreadPoolExecutor(max_workers=4))
    services_pb2_grpc.add_AsyncInferenceServicer_to_server(policy_server, grpc_server)
    grpc_server.add_insecure_port(f"{cfg.host}:{cfg.port}")
    grpc_server.start()
    policy_server.logger.info("OpenFlex PI05 PolicyServer started on %s:%s", cfg.host, cfg.port)
    try:
        while not policy_server.shutdown_event.is_set():
            time.sleep(1)
    except KeyboardInterrupt:
        policy_server.stop()
    finally:
        grpc_server.stop(0)


def _parse_bool(text: str) -> bool:
    return text.strip().lower() in {"1", "true", "yes", "on"}


def _parse_args(argv: list[str] | None = None) -> OpenFlexPI05PolicyServerConfig:
    parser = argparse.ArgumentParser(description="Run an OpenFlex PI05 async policy server with RTC support")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--inference_latency", type=float, default=1.0 / 30.0)
    parser.add_argument("--obs_queue_timeout", type=float, default=2.0)
    parser.add_argument("--rtc.enabled", dest="rtc_enabled", type=_parse_bool, default=False)
    parser.add_argument("--rtc.execution_horizon", dest="rtc_execution_horizon", type=int, default=10)
    parser.add_argument("--rtc.max_guidance_weight", dest="rtc_max_guidance_weight", type=float, default=1.0)
    parser.add_argument("--rtc.prefix_attention_schedule", dest="rtc_prefix_attention_schedule", default="exp")
    args = parser.parse_args(argv)
    schedule_name = args.rtc_prefix_attention_schedule.upper()
    schedule = getattr(RTCAttentionSchedule, schedule_name)
    return OpenFlexPI05PolicyServerConfig(
        host=args.host,
        port=args.port,
        fps=args.fps,
        inference_latency=args.inference_latency,
        obs_queue_timeout=args.obs_queue_timeout,
        rtc=RTCConfig(
            enabled=args.rtc_enabled,
            execution_horizon=args.rtc_execution_horizon,
            max_guidance_weight=args.rtc_max_guidance_weight,
            prefix_attention_schedule=schedule,
        ),
    )


if __name__ == "__main__":
    serve(_parse_args())
