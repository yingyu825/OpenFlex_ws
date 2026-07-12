#!/usr/bin/env python3
"""OpenFlex recorder copy with XVLA deployment compatibility.

This entrypoint keeps XVLA-specific runtime fixes out of the shared OpenFlex
recorder. It preserves the checkpoint and LeRobot source tree, then delegates to
the existing local recorder.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import torch
import lerobot.policies.factory as policy_factory
import lerobot.scripts.lerobot_record as upstream
from lerobot.configs.types import FeatureType, NormalizationMode
from lerobot.processor.normalize_processor import UnnormalizerProcessorStep
from lerobot.utils.constants import ACTION

XVLA_TOKENIZER_PATH_ENV = "XVLA_TOKENIZER_PATH"
XVLA_ALLOW_ACTION_DIM_PADDING_ENV = "XVLA_ALLOW_ACTION_DIM_PADDING"
XVLA_RENAME_MAP = {
    "observation.images.head": "observation.images.image",
    "observation.images.left_wrist": "observation.images.image2",
    "observation.images.right_wrist": "observation.images.image3",
}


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


def _optional_tokenizer_path() -> str | None:
    tokenizer_path = os.environ.get(XVLA_TOKENIZER_PATH_ENV)
    if not tokenizer_path:
        return None

    path = Path(tokenizer_path).expanduser()
    if not path.exists():
        raise FileNotFoundError(
            f"{XVLA_TOKENIZER_PATH_ENV} does not exist: {path}. "
            "Set it to the local facebook-bart-large tokenizer directory."
        )
    return str(path)


def _xvla_policy_requested(cfg) -> bool:
    policy_cfg = getattr(cfg, "policy", None)
    return bool(policy_cfg is not None and getattr(policy_cfg, "type", None) == "xvla")


def _env_flag(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in {"1", "true", "yes", "on"}


def _feature_shape_dim(feature) -> int | None:
    shape = getattr(feature, "shape", None)
    if shape is None and isinstance(feature, dict):
        shape = feature.get("shape")
    if not shape:
        return None
    return int(shape[-1])


def _normalized_values_for_zero_action_channels(processor, action: torch.Tensor, start: int, end: int) -> torch.Tensor:
    norm_mode = processor.norm_map.get(FeatureType.ACTION, NormalizationMode.IDENTITY)
    stats = processor._tensor_stats.get(ACTION, {})
    pad_shape = list(action.shape)
    pad_shape[-1] = end - start

    if norm_mode == NormalizationMode.MEAN_STD and "mean" in stats and "std" in stats:
        mean = stats["mean"][start:end].to(device=action.device, dtype=action.dtype)
        std = stats["std"][start:end].to(device=action.device, dtype=action.dtype)
        denom = torch.where(
            std.abs() > processor.eps,
            std,
            torch.ones_like(std),
        )
        values = -mean / denom
        return values.expand(*pad_shape)

    if norm_mode == NormalizationMode.IDENTITY:
        return action.new_zeros(pad_shape)

    # Fallback for unsupported normalization modes. This preserves the old
    # behavior of appending normalized zeros instead of failing before control.
    return action.new_zeros(pad_shape)


def _pad_action_for_xvla_unnormalizer(processor, action: torch.Tensor) -> torch.Tensor:
    target_dim = _feature_shape_dim(processor.features.get(ACTION))
    if target_dim is None and ACTION in processor._tensor_stats:
        first_stat = next(iter(processor._tensor_stats[ACTION].values()), None)
        if first_stat is not None and first_stat.ndim > 0:
            target_dim = int(first_stat.shape[-1])

    if target_dim is None or action.shape[-1] == target_dim:
        return action
    if not _env_flag(XVLA_ALLOW_ACTION_DIM_PADDING_ENV):
        raise ValueError(
            f"XVLA action dim mismatch: policy produced {action.shape[-1]} dims but postprocessor "
            f"expects {target_dim}. Retrain/export the XVLA checkpoint with --policy.max_action_dim="
            f"{target_dim}. To run an old 20D checkpoint temporarily, set "
            f"{XVLA_ALLOW_ACTION_DIM_PADDING_ENV}=1."
        )
    if action.shape[-1] > target_dim:
        upstream.logging.warning(
            "XVLA action dim %d is larger than postprocessor action dim %d; truncating.",
            action.shape[-1],
            target_dim,
        )
        return action[..., :target_dim]

    pad = _normalized_values_for_zero_action_channels(processor, action, action.shape[-1], target_dim)
    if not getattr(processor, "_xvla_dim_padding_logged", False):
        upstream.logging.warning(
            "XVLA action dim %d is smaller than postprocessor action dim %d; padding missing channels "
            "so they unnormalize to zero.",
            action.shape[-1],
            target_dim,
        )
        processor._xvla_dim_padding_logged = True
    return torch.cat([action, pad], dim=-1)


def register_xvla_runtime_compat() -> None:
    original_make_policy = upstream.make_policy
    original_make_pre_post_processors = upstream.make_pre_post_processors
    original_unnormalize_action = UnnormalizerProcessorStep._normalize_action

    def normalize_action_xvla_dim_compat(self, action: torch.Tensor, inverse: bool) -> torch.Tensor:
        if inverse:
            action = _pad_action_for_xvla_unnormalizer(self, action)
        return original_unnormalize_action(self, action, inverse)

    def make_policy_xvla_compat(cfg, *args, **kwargs):
        if getattr(cfg, "type", None) == "xvla":
            rename_map = kwargs.get("rename_map")
            if not rename_map:
                kwargs["rename_map"] = XVLA_RENAME_MAP
        return original_make_policy(cfg, *args, **kwargs)

    def make_pre_post_processors_xvla_compat(*args, **kwargs):
        policy_cfg = kwargs.get("policy_cfg")
        if policy_cfg is None and args:
            policy_cfg = args[0]

        if getattr(policy_cfg, "type", None) == "xvla":
            overrides = dict(kwargs.get("preprocessor_overrides") or {})

            rename_overrides = dict(overrides.get("rename_observations_processor", {}))
            if not rename_overrides.get("rename_map"):
                rename_overrides["rename_map"] = XVLA_RENAME_MAP
            overrides["rename_observations_processor"] = rename_overrides

            tokenizer_path = _optional_tokenizer_path()
            if tokenizer_path is not None:
                tokenizer_overrides = dict(overrides.get("tokenizer_processor", {}))
                tokenizer_overrides["tokenizer_name"] = tokenizer_path
                overrides["tokenizer_processor"] = tokenizer_overrides
                upstream.logging.info(
                    "Using XVLA tokenizer override from %s: %s",
                    XVLA_TOKENIZER_PATH_ENV,
                    tokenizer_path,
                )

            kwargs["preprocessor_overrides"] = overrides

        return original_make_pre_post_processors(*args, **kwargs)

    policy_factory.make_policy = make_policy_xvla_compat
    policy_factory.make_pre_post_processors = make_pre_post_processors_xvla_compat
    upstream.make_policy = make_policy_xvla_compat
    upstream.make_pre_post_processors = make_pre_post_processors_xvla_compat
    UnnormalizerProcessorStep._normalize_action = normalize_action_xvla_dim_compat


ensure_openflex_python_paths()
register_xvla_runtime_compat()

from lerobot_record_openflex import main  # noqa: E402


if __name__ == "__main__":
    main()
