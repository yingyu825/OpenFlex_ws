#!/usr/bin/env python3
"""OpenFlex recorder copy with PI05 deployment compatibility.

This entrypoint keeps PI05-specific runtime fixes out of the shared OpenFlex
recorder. It preserves checkpoint and LeRobot source files, then delegates to
the existing local recorder.
"""

from __future__ import annotations

import os
import sys
import gc
import time
from dataclasses import dataclass, field
from pathlib import Path
from types import ModuleType

from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.pi05.configuration_pi05 import PI05Config
from lerobot.processor.pipeline import DataProcessorPipeline

PI05_TOKENIZER_PATH_ENV = "PI05_TOKENIZER_PATH"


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
class OpenFlexPI05CompatConfig(PI05Config):
    use_relative_actions: bool = False
    relative_exclude_joints: list[str] = field(default_factory=list)
    action_feature_names: list[str] = field(default_factory=list)


def register_pi05_compat_config() -> None:
    PreTrainedConfig._choice_registry["pi05"] = OpenFlexPI05CompatConfig


def register_pi05_low_memory_loader() -> None:
    if os.environ.get("OPENFLEX_PI05_LOW_MEMORY_LOAD", "1").lower() in {"0", "false", "no"}:
        return

    import torch
    from accelerate import init_empty_weights
    from safetensors.torch import load_file
    from transformers.utils import cached_file

    from lerobot.policies.pi05.modeling_pi05 import PI05Policy, PI05Pytorch

    original_sample_noise = PI05Pytorch.sample_noise

    def sample_noise_pi05_dtype_compat(self, shape, device):
        noise = original_sample_noise(self, shape, device)
        target_dtype = self.action_in_proj.weight.dtype
        if noise.dtype != target_dtype:
            noise = noise.to(dtype=target_dtype)
        return noise

    PI05Pytorch.sample_noise = sample_noise_pi05_dtype_compat

    def _cast_first_linear_arg_to_weight_dtype(module, inputs):
        if not inputs:
            return None
        tensor = inputs[0]
        weight = getattr(module, "weight", None)
        if (
            not isinstance(tensor, torch.Tensor)
            or weight is None
            or not torch.is_floating_point(tensor)
            or tensor.dtype == weight.dtype
        ):
            return None
        return (tensor.to(dtype=weight.dtype), *inputs[1:])

    def _register_pi05_dtype_hooks(policy) -> None:
        pi05_model = getattr(policy, "model", policy)
        registered: list[str] = []
        for name in (
            "action_in_proj",
            "time_mlp_in",
            "time_mlp_out",
            "action_out_proj",
        ):
            module = getattr(pi05_model, name, None)
            if module is None or getattr(module, "_openflex_pi05_dtype_hook_registered", False):
                continue
            module.register_forward_pre_hook(_cast_first_linear_arg_to_weight_dtype)
            module._openflex_pi05_dtype_hook_registered = True
            registered.append(name)
        if registered:
            print(f"Registered PI05 dtype compatibility hooks for: {', '.join(registered)}")

    def _log_loading_keys(missing_keys: list[str], unexpected_keys: list[str]) -> None:
        if missing_keys:
            print(f"Missing keys when loading state dict: {len(missing_keys)} keys")
            for key in missing_keys[:5]:
                print(f"  - {key}")
            if len(missing_keys) > 5:
                print(f"  ... and {len(missing_keys) - 5} more")

        if unexpected_keys:
            print(f"Unexpected keys when loading state dict: {len(unexpected_keys)} keys")
            for key in unexpected_keys[:5]:
                print(f"  - {key}")
            if len(unexpected_keys) > 5:
                print(f"  ... and {len(unexpected_keys) - 5} more")

        if not missing_keys and not unexpected_keys:
            print("All keys loaded successfully.")

    def _materialize_pi05_meta_buffers(model, target_device: str) -> None:
        device = torch.device(target_device)
        repaired: list[str] = []

        for module_name, module in model.named_modules():
            buffer = getattr(module, "inv_freq", None)
            if (
                buffer is not None
                and getattr(buffer, "is_meta", False)
                and hasattr(module, "rope_init_fn")
                and hasattr(module, "config")
            ):
                inv_freq, attention_scaling = module.rope_init_fn(module.config, device)
                module.register_buffer("inv_freq", inv_freq, persistent=False)
                module.original_inv_freq = module.inv_freq
                module.attention_scaling = attention_scaling
                repaired.append(f"{module_name}.inv_freq")

            buffer = getattr(module, "position_ids", None)
            if buffer is not None and getattr(buffer, "is_meta", False):
                num_positions = getattr(module, "num_positions", None)
                if num_positions is None and hasattr(module, "position_embedding"):
                    num_positions = module.position_embedding.num_embeddings
                if num_positions is not None:
                    position_ids = torch.arange(num_positions, device=device).expand((1, -1))
                    module.register_buffer("position_ids", position_ids, persistent=False)
                    repaired.append(f"{module_name}.position_ids")

        meta_params = [name for name, param in model.named_parameters() if getattr(param, "is_meta", False)]
        meta_buffers = [name for name, buf in model.named_buffers() if getattr(buf, "is_meta", False)]
        if meta_params or meta_buffers:
            raise RuntimeError(
                "PI05 low-memory loader still has tensors on meta after loading. "
                f"meta_params={meta_params[:10]} meta_buffers={meta_buffers[:10]}"
            )
        if repaired:
            print(f"Materialized {len(repaired)} PI05 non-persistent buffers from module configs.")

    @classmethod
    def from_pretrained_low_memory(
        cls,
        pretrained_name_or_path,
        *,
        config=None,
        force_download=False,
        resume_download=None,
        proxies=None,
        token=None,
        cache_dir=None,
        local_files_only=False,
        revision=None,
        strict=True,
        **kwargs,
    ):
        print(
            "The PI05 model is a direct port of the OpenPI implementation.\n"
            "This implementation follows the original OpenPI structure for compatibility.\n"
            "Original implementation: https://github.com/Physical-Intelligence/openpi"
        )
        if pretrained_name_or_path is None:
            raise ValueError("pretrained_name_or_path is required")

        if config is None:
            config = PreTrainedConfig.from_pretrained(
                pretrained_name_or_path=pretrained_name_or_path,
                force_download=force_download,
                resume_download=resume_download,
                proxies=proxies,
                token=token,
                cache_dir=cache_dir,
                local_files_only=local_files_only,
                revision=revision,
                **kwargs,
            )

        target_device = config.device or "cpu"
        print(f"OpenFlex PI05 compat: low-memory model init on meta, target device={target_device}")

        original_device = config.device
        config.device = "meta"
        try:
            with init_empty_weights():
                model = cls(config, **kwargs)
        finally:
            config.device = original_device
        model.config.device = target_device

        model_path = Path(pretrained_name_or_path).expanduser()
        if model_path.is_dir():
            resolved_file = model_path / "model.safetensors"
            if not resolved_file.is_file():
                raise FileNotFoundError(f"model.safetensors not found in {model_path}")
        else:
            resolved_file = cached_file(
                pretrained_name_or_path,
                "model.safetensors",
                cache_dir=cache_dir or kwargs.get("cache_dir"),
                force_download=force_download or kwargs.get("force_download", False),
                resume_download=resume_download or kwargs.get("resume_download"),
                proxies=proxies or kwargs.get("proxies"),
                token=token or kwargs.get("token"),
                revision=revision or kwargs.get("revision"),
                local_files_only=local_files_only or kwargs.get("local_files_only", False),
            )
            if resolved_file is None:
                raise FileNotFoundError(f"model.safetensors not found in {pretrained_name_or_path}")

        print(f"Loading model from: {resolved_file}")
        original_state_dict = load_file(str(resolved_file), device="cpu")
        expected_numel = sum(tensor.numel() for tensor in model.state_dict().values())
        zero_keys = [key for key, tensor in original_state_dict.items() if tensor.numel() == 0]
        nonzero_items = [
            (key, tensor) for key, tensor in original_state_dict.items() if tensor.numel() != 0
        ]
        if (
            len(nonzero_items) == 1
            and len(zero_keys) == len(original_state_dict) - 1
            and nonzero_items[0][1].ndim == 1
            and nonzero_items[0][1].numel() < expected_numel
        ):
            shard_key, shard_tensor = nonzero_items[0]
            world_size_estimate = (expected_numel + shard_tensor.numel() - 1) // shard_tensor.numel()
            raise RuntimeError(
                "The selected PI05 model.safetensors is an FSDP flat-parameter shard, "
                "not a complete deployable checkpoint. "
                f"Found one non-empty tensor {shard_key!r} with {shard_tensor.numel()} values and "
                f"{len(zero_keys)} zero-length placeholders, but this PI05 model needs "
                f"{expected_numel} parameter values. This looks like rank 0 of about "
                f"{world_size_estimate} training shards. Export or provide the full unsharded "
                "pretrained_model/model.safetensors, or provide all rank shards so they can be merged. "
                "Refusing to run with partial weights."
            )

        fixed_state_dict = model._fix_pytorch_state_dict_keys(original_state_dict, model.config)
        remapped_state_dict = {}
        remap_count = 0
        for key, value in fixed_state_dict.items():
            if key.startswith("model."):
                remapped_state_dict[key] = value
            else:
                remapped_state_dict[f"model.{key}"] = value
                remap_count += 1

        if remap_count > 0:
            print(f"Remapped {remap_count} state dict keys")

        missing_keys, unexpected_keys = model.load_state_dict(
            remapped_state_dict, strict=strict, assign=True
        )
        _log_loading_keys(missing_keys, unexpected_keys)

        del original_state_dict, fixed_state_dict, remapped_state_dict
        gc.collect()

        if target_device != "cpu" and torch.cuda.is_available():
            torch.cuda.empty_cache()
        _materialize_pi05_meta_buffers(model, target_device)
        model.to(target_device)
        _register_pi05_dtype_hooks(model)
        model.eval()
        return model

    PI05Policy.from_pretrained = from_pretrained_low_memory


def register_transformers_pi05_runtime_compat() -> None:
    from transformers.models.gemma import modeling_gemma

    def gated_residual_pi05_compat(residual, hidden_states, gate=None):
        if gate is None:
            return residual + hidden_states
        return residual + hidden_states * gate

    check_module = ModuleType("transformers.models.siglip.check")

    def check_whether_transformers_replace_is_installed_correctly() -> bool:
        return True

    check_module.check_whether_transformers_replace_is_installed_correctly = (
        check_whether_transformers_replace_is_installed_correctly
    )

    modeling_gemma._gated_residual = gated_residual_pi05_compat
    sys.modules["transformers.models.siglip.check"] = check_module

    import transformers.models.siglip as siglip_module

    siglip_module.check = check_module


def register_optional_pi05_tokenizer_override() -> None:
    tokenizer_path = os.environ.get(PI05_TOKENIZER_PATH_ENV)
    if not tokenizer_path:
        return

    path = Path(tokenizer_path).expanduser()
    if not path.exists():
        raise FileNotFoundError(
            f"{PI05_TOKENIZER_PATH_ENV} does not exist: {path}. "
            "Configure it to the local google-paligemma-3b-pt-224 tokenizer directory."
        )

    original_build_steps = DataProcessorPipeline._build_steps_with_overrides.__func__

    def build_steps_with_pi05_tokenizer_override(
        cls,
        loaded_config,
        overrides,
        model_id,
        base_path,
        hub_download_kwargs,
    ):
        overrides = dict(overrides or {})
        has_tokenizer_step = any(
            isinstance(step, dict)
            and step.get("registry_name") == "tokenizer_processor"
            for step in loaded_config.get("steps", [])
        )
        if has_tokenizer_step:
            tokenizer_overrides = dict(overrides.get("tokenizer_processor", {}))
            tokenizer_overrides.setdefault("tokenizer_name", str(path))
            overrides["tokenizer_processor"] = tokenizer_overrides
        return original_build_steps(
            cls,
            loaded_config,
            overrides,
            model_id,
            base_path,
            hub_download_kwargs,
        )

    DataProcessorPipeline._build_steps_with_overrides = classmethod(
        build_steps_with_pi05_tokenizer_override
    )


def register_pi05_queue_timing_monitor() -> None:
    import torch

    from lerobot.policies.pi05.modeling_pi05 import PI05Policy

    if getattr(PI05Policy.select_action, "_openflex_queue_timing_wrapped", False):
        return

    original_select_action = PI05Policy.select_action

    @torch.no_grad()
    def select_action_with_queue_timing(self, batch, *args, **kwargs):
        assert not self._rtc_enabled(), (
            "RTC is not supported for select_action, use it with predict_action_chunk"
        )

        queue = getattr(self, "_action_queue", None)
        queue_before = len(queue) if queue is not None else None
        refill = bool(queue is not None and queue_before == 0)
        info = {
            "queue_before": queue_before,
            "refill": refill,
            "chunk_s": None,
            "queue_after_refill": None,
            "queue_after": None,
        }

        if not refill:
            action = original_select_action(self, batch, *args, **kwargs)
            info["queue_after"] = len(queue) if queue is not None else None
            self._openflex_last_queue_timing = info
            return action

        self.eval()
        chunk_start_s = time.perf_counter()
        actions = self.predict_action_chunk(batch)[:, : self.config.n_action_steps]
        info["chunk_s"] = time.perf_counter() - chunk_start_s
        self._action_queue.extend(actions.transpose(0, 1))
        info["queue_after_refill"] = len(self._action_queue)
        action = self._action_queue.popleft()
        info["queue_after"] = len(self._action_queue)
        self._openflex_last_queue_timing = info
        return action

    select_action_with_queue_timing._openflex_queue_timing_wrapped = True
    PI05Policy.select_action = select_action_with_queue_timing


register_pi05_compat_config()
register_transformers_pi05_runtime_compat()
register_pi05_low_memory_loader()
register_optional_pi05_tokenizer_override()
register_pi05_queue_timing_monitor()
ensure_openflex_python_paths()

from lerobot_record_openflex import main  # noqa: E402


if __name__ == "__main__":
    main()
