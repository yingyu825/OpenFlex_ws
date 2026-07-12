#!/usr/bin/env python3
"""Convert OpenFlex LeRobot datasets between base/action schemas.

Without ``--schema-config`` this keeps the original behavior: preserve the
arm/head action prefix and replace the base action suffix with one future odom
pose label:

    base_target_x, base_target_y, base_target_theta

With ``--schema-config`` the converter rewrites scalar observation/action
vectors to match the selected OpenFlex schema YAML. This is intended for taking
large previously-recorded datasets and producing the exact feature set used by
current inference, for example LIO velocity observations plus /cmd_vel velocity
actions:

    observation.state: chassis.lio_vx, chassis.lio_vy, chassis.lio_wz, ...
    action:            chassis.kin_vx, chassis.kin_vy, chassis.kin_wz, ...

Image/video data is not transcoded; metadata is filtered so training only sees
the camera streams enabled by the schema.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import yaml


OPENFLEX_VLA_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = OPENFLEX_VLA_DIR.parents[1]
DEFAULT_SCHEMA_DIR = OPENFLEX_VLA_DIR / "config" / "schemas"

ARM_HEAD_DIMS = 18
NEW_BASE_NAMES = ["base_target_x", "base_target_y", "base_target_theta"]
STATE_ODOM_NAMES = ("odom_x", "odom_y", "odom_theta")
BASE_TRAJECTORY_DT = 0.2

LEFT_JOINT_NAMES = [
    "openarmx_left_joint1",
    "openarmx_left_joint2",
    "openarmx_left_joint3",
    "openarmx_left_joint4",
    "openarmx_left_joint5",
    "openarmx_left_joint6",
    "openarmx_left_joint7",
    "openarmx_left_finger_joint1",
]
RIGHT_JOINT_NAMES = [
    "openarmx_right_joint1",
    "openarmx_right_joint2",
    "openarmx_right_joint3",
    "openarmx_right_joint4",
    "openarmx_right_joint5",
    "openarmx_right_joint6",
    "openarmx_right_joint7",
    "openarmx_right_finger_joint1",
]
HEAD_JOINT_NAMES = [
    "openarmx_head_yaw_joint",
    "openarmx_head_pitch_joint",
]
LIFT_JOINT_NAME = "lift_joint"

SCALAR_COLUMNS = ("observation.state", "action")


@dataclass(frozen=True)
class FeaturePlan:
    names: list[str]
    source_indexes: list[int | None]
    derived: list[str | None]


@dataclass(frozen=True)
class SchemaPlan:
    schema_path: Path
    schema_name: str
    obs_names: list[str]
    action_names: list[str]
    enabled_images: set[str]
    feature_plans: dict[str, FeaturePlan]
    base_derivation_dt: float


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Rewrite an OpenFlex LeRobot dataset action to future odom pose labels, "
            "or convert scalar features to an OpenFlex schema YAML."
        )
    )
    parser.add_argument(
        "--dataset",
        required=True,
        type=Path,
        help="Input LeRobot dataset directory, e.g. ~/.cache/huggingface/lerobot/local/name",
    )
    parser.add_argument(
        "--output-dataset",
        type=Path,
        default=None,
        help="Optional output dataset directory. If omitted, convert --dataset in place.",
    )
    parser.add_argument(
        "--schema-config",
        "--schema_config",
        dest="schema_config",
        default=None,
        help=(
            "OpenFlex schema YAML. When set, convert observation.state/action/camera metadata "
            "to this planning format instead of only generating future odom action."
        ),
    )
    parser.add_argument(
        "--horizon",
        type=int,
        default=24,
        help="Future frame offset for legacy future-odom action mode. Default: 24.",
    )
    parser.add_argument(
        "--arm-head-dims",
        type=int,
        default=ARM_HEAD_DIMS,
        help="Legacy mode: number of non-base action dims to preserve. Default: 18.",
    )
    parser.add_argument(
        "--base-trajectory-dt",
        type=float,
        default=None,
        help=(
            "Seconds per integrated base path point when deriving chassis.kin_* "
            "from old base_target/base_path labels. Default: infer from future-odom "
            "metadata when available, otherwise 0.2."
        ),
    )
    parser.add_argument(
        "--allow-missing",
        action="store_true",
        help="Schema mode only: fill missing requested scalar fields with 0.0 instead of failing.",
    )
    parser.add_argument(
        "--no-backup",
        action="store_true",
        help="Do not create a data/meta backup when converting in place.",
    )
    parser.add_argument(
        "--overwrite-output",
        action="store_true",
        help="Allow replacing an existing --output-dataset directory.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate and print the conversion plan without writing files.",
    )
    return parser.parse_args()


def normalize_angle(values: np.ndarray | float) -> np.ndarray | float:
    return ((values + math.pi) % (2.0 * math.pi) - math.pi).astype(np.float32) if isinstance(values, np.ndarray) else math.atan2(math.sin(values), math.cos(values))


def fixed_size_list_array(values: np.ndarray) -> pa.FixedSizeListArray:
    values = np.asarray(values, dtype=np.float32)
    flat = pa.array(values.reshape(-1), type=pa.float32())
    return pa.FixedSizeListArray.from_arrays(flat, values.shape[1])


def compute_stats(values: np.ndarray) -> dict[str, list]:
    arr = np.asarray(values)
    if arr.ndim == 1:
        arr = arr[:, None]
    if arr.shape[0] == 0:
        raise ValueError("Cannot compute stats for an empty array")
    return {
        "min": arr.min(axis=0).astype(float).tolist(),
        "max": arr.max(axis=0).astype(float).tolist(),
        "mean": arr.mean(axis=0).astype(float).tolist(),
        "std": arr.std(axis=0).astype(float).tolist(),
        "count": [int(arr.shape[0])] * arr.shape[1],
        "q01": np.quantile(arr, 0.01, axis=0).astype(float).tolist(),
        "q10": np.quantile(arr, 0.10, axis=0).astype(float).tolist(),
        "q50": np.quantile(arr, 0.50, axis=0).astype(float).tolist(),
        "q90": np.quantile(arr, 0.90, axis=0).astype(float).tolist(),
        "q99": np.quantile(arr, 0.99, axis=0).astype(float).tolist(),
    }


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, data: dict) -> None:
    path.write_text(json.dumps(data, indent=4, ensure_ascii=False) + "\n", encoding="utf-8")


def load_info(dataset: Path) -> dict:
    info_path = dataset / "meta" / "info.json"
    if not info_path.exists():
        raise FileNotFoundError(f"Missing {info_path}")
    return read_json(info_path)


def resolve_schema_path(value: str) -> Path:
    raw = Path(value).expanduser()
    candidates: list[Path] = []
    names = [raw]
    if raw.suffix not in {".yaml", ".yml"}:
        names.extend([raw.with_suffix(".yaml"), raw.with_suffix(".yml")])
    for name in names:
        if name.is_absolute():
            candidates.append(name)
        else:
            candidates.extend([Path.cwd() / name, DEFAULT_SCHEMA_DIR / name])
    for candidate in candidates:
        if candidate.exists():
            return candidate.resolve()
    return candidates[0].resolve()


def load_schema(path_value: str) -> tuple[Path, dict[str, Any]]:
    path = resolve_schema_path(path_value)
    if not path.exists():
        raise FileNotFoundError(f"OpenFlex schema_config does not exist: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"OpenFlex schema_config must contain a YAML mapping: {path}")
    version = int(data.get("version", 1))
    if version != 1:
        raise ValueError(f"Unsupported OpenFlex schema version {version}; expected 1")
    return path, data


def get_in(data: dict | None, path: Iterable[str], default: Any = None) -> Any:
    value: Any = data
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return value


def enabled(schema: dict, path: tuple[str, ...], default: bool = False) -> bool:
    return bool(get_in(schema, path + ("enabled",), default))


def field_enabled(schema: dict, path: tuple[str, ...], field: str, default: bool = False) -> bool:
    return bool(get_in(schema, path + ("fields", field), default))


def prepare_dataset(args: argparse.Namespace) -> Path:
    source = args.dataset.expanduser().resolve()
    if not source.exists():
        raise FileNotFoundError(f"Dataset does not exist: {source}")
    if args.dry_run:
        return source

    if args.output_dataset is None:
        if not args.no_backup:
            stamp = time.strftime("%Y%m%d_%H%M%S")
            suffix = "schema" if args.schema_config else f"future_odom_k{args.horizon}"
            backup = source.parent / f"{source.name}_pre_{suffix}_{stamp}"
            backup.mkdir(parents=True, exist_ok=False)
            shutil.copytree(source / "data", backup / "data")
            shutil.copytree(source / "meta", backup / "meta")
            if (source / "videos").exists():
                shutil.copytree(source / "videos", backup / "videos")
            print(f"backup: {backup}")
        return source

    output = args.output_dataset.expanduser().resolve()
    if output.exists():
        if not args.overwrite_output:
            raise FileExistsError(f"{output} exists; pass --overwrite-output to replace it")
        shutil.rmtree(output)
    shutil.copytree(source, output)
    print(f"copied dataset: {source} -> {output}")
    return output


def odom_slice_from_info(info: dict) -> slice:
    names = info["features"]["observation.state"]["names"]
    indexes = [names.index(name) for name in STATE_ODOM_NAMES]
    if indexes != list(range(indexes[0], indexes[0] + 3)):
        raise ValueError(f"Odom fields must be contiguous; got indexes {indexes}")
    return slice(indexes[0], indexes[0] + 3)


def rewrite_future_odom_data_file(
    path: Path,
    *,
    arm_head_dims: int,
    horizon: int,
    odom_slice: slice,
) -> tuple[np.ndarray, dict[int, np.ndarray]]:
    table = pq.read_table(path)
    actions = np.asarray(table["action"].to_pylist(), dtype=np.float32)
    states = np.asarray(table["observation.state"].to_pylist(), dtype=np.float32)
    episodes = np.asarray(table["episode_index"].to_pylist(), dtype=np.int64)

    if actions.ndim != 2 or actions.shape[1] < arm_head_dims:
        raise ValueError(f"{path}: action dim {actions.shape} cannot preserve {arm_head_dims} dims")
    if states.shape[1] < odom_slice.stop:
        raise ValueError(f"{path}: observation.state dim {states.shape[1]} is too small")

    new_actions = np.empty((actions.shape[0], arm_head_dims + 3), dtype=np.float32)
    new_actions[:, :arm_head_dims] = actions[:, :arm_head_dims]

    for episode in np.unique(episodes):
        idxs = np.flatnonzero(episodes == episode)
        odom = states[idxs, odom_slice].astype(np.float32)
        target_offsets = np.minimum(np.arange(len(idxs)) + horizon, len(idxs) - 1)
        targets = odom[target_offsets]
        targets[:, 2] = normalize_angle(targets[:, 2])
        new_actions[idxs, arm_head_dims:] = targets

    columns = []
    for name in table.column_names:
        if name == "action":
            columns.append(fixed_size_list_array(new_actions))
        else:
            columns.append(table[name])
    new_table = pa.table(columns, names=table.column_names)
    new_table = new_table.replace_schema_metadata(
        make_hf_metadata_from_columns(new_table, {"action": new_actions.shape[1]})
    )
    pq.write_table(new_table, path)

    per_episode = {
        int(episode): new_actions[np.flatnonzero(episodes == episode)]
        for episode in np.unique(episodes)
    }
    return new_actions, per_episode


def make_hf_metadata_from_columns(table: pa.Table, vector_lengths: dict[str, int]) -> dict[bytes, bytes]:
    metadata = dict(table.schema.metadata or {})
    features: dict[str, dict] = {}
    for name in table.column_names:
        if name in vector_lengths:
            features[name] = {
                "feature": {"dtype": "float32", "_type": "Value"},
                "length": int(vector_lengths[name]),
                "_type": "List",
            }
        elif name == "timestamp":
            features[name] = {"dtype": "float32", "_type": "Value"}
        else:
            features[name] = {"dtype": "int64", "_type": "Value"}
    metadata[b"huggingface"] = json.dumps(
        {"info": {"features": features}, "fingerprint": "openflex_schema_convert"},
        separators=(",", ":"),
    ).encode()
    return metadata


def update_future_odom_info(dataset: Path, *, arm_head_dims: int, action_dim: int, horizon: int) -> None:
    path = dataset / "meta" / "info.json"
    info = read_json(path)
    names = info["features"]["action"]["names"]
    if len(names) < arm_head_dims:
        raise ValueError(f"Cannot preserve {arm_head_dims} action names from {len(names)} names")
    info["features"]["action"]["names"] = names[:arm_head_dims] + NEW_BASE_NAMES
    info["features"]["action"]["shape"] = [action_dim]
    info.setdefault("openflex_future_odom_action", {})
    info["openflex_future_odom_action"].update(
        {
            "horizon_frames": int(horizon),
            "source": "observation.state.odom_x/y/theta",
            "coordinate_mode": "episode_local",
        }
    )
    write_json(path, info)


def update_global_stats(dataset: Path, updates: dict[str, np.ndarray]) -> None:
    path = dataset / "meta" / "stats.json"
    if not path.exists():
        return
    stats = read_json(path)
    for key, values in updates.items():
        stats[key] = compute_stats(values)
    write_json(path, stats)


def update_episode_stats(dataset: Path, per_episode: dict[int, dict[str, np.ndarray]]) -> None:
    for path in sorted((dataset / "meta" / "episodes").glob("chunk-*/file-*.parquet")):
        table = pq.read_table(path)
        episodes = [int(ep) for ep in table["episode_index"].to_pylist()]
        columns = []
        for name in table.column_names:
            matched_key = None
            matched_stat = None
            for key in SCALAR_COLUMNS:
                prefix = f"stats/{key}/"
                if name.startswith(prefix):
                    matched_key = key
                    matched_stat = name.rsplit("/", 1)[-1]
                    break
            if matched_key is not None and matched_stat is not None:
                values = [
                    compute_stats(per_episode[int(ep)][matched_key])[matched_stat]
                    for ep in episodes
                    if int(ep) in per_episode
                ]
                if len(values) != len(episodes):
                    missing = [ep for ep in episodes if ep not in per_episode]
                    raise KeyError(f"{path}: missing computed stats for episode(s) {missing}")
                value_type = pa.int64() if matched_stat == "count" else pa.float64()
                columns.append(pa.array(values, type=pa.list_(value_type)))
            else:
                columns.append(table[name])
        pq.write_table(pa.table(columns, names=table.column_names), path)


def _append_if(items: list[str], condition: bool, value: str) -> None:
    if condition:
        items.append(value)


def schema_observation_names(schema: dict) -> list[str]:
    names: list[str] = []

    if enabled(schema, ("observations", "arms", "left"), True) and bool(
        get_in(schema, ("observations", "arms", "left", "positions"), True)
    ):
        names.extend(f"{joint}.pos" for joint in LEFT_JOINT_NAMES)
    if enabled(schema, ("observations", "arms", "right"), True) and bool(
        get_in(schema, ("observations", "arms", "right", "positions"), True)
    ):
        names.extend(f"{joint}.pos" for joint in RIGHT_JOINT_NAMES)

    if enabled(schema, ("observations", "head"), False) and bool(
        get_in(schema, ("observations", "head", "positions"), False)
    ):
        names.extend(f"{joint}.pos" for joint in HEAD_JOINT_NAMES)

    if enabled(schema, ("observations", "lift"), False):
        _append_if(
            names,
            bool(get_in(schema, ("observations", "lift", "position"), False)),
            f"{LIFT_JOINT_NAME}.pos",
        )
        _append_if(
            names,
            bool(get_in(schema, ("observations", "lift", "velocity"), False)),
            f"{LIFT_JOINT_NAME}.vel",
        )

    if enabled(schema, ("observations", "chassis", "lio_pose"), False):
        _append_if(names, field_enabled(schema, ("observations", "chassis", "lio_pose"), "x"), "chassis.lio_odom_x")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "lio_pose"), "y"), "chassis.lio_odom_y")
        _append_if(
            names,
            field_enabled(schema, ("observations", "chassis", "lio_pose"), "theta"),
            "chassis.lio_odom_theta",
        )
    if enabled(schema, ("observations", "chassis", "lio_velocity"), False):
        _append_if(names, field_enabled(schema, ("observations", "chassis", "lio_velocity"), "vx"), "chassis.lio_vx")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "lio_velocity"), "vy"), "chassis.lio_vy")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "lio_velocity"), "wz"), "chassis.lio_wz")
    if enabled(schema, ("observations", "chassis", "map_pose"), False):
        _append_if(names, field_enabled(schema, ("observations", "chassis", "map_pose"), "x"), "chassis.map_x")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "map_pose"), "y"), "chassis.map_y")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "map_pose"), "theta"), "chassis.map_theta")
    if enabled(schema, ("observations", "chassis", "fk_velocity"), False):
        _append_if(names, field_enabled(schema, ("observations", "chassis", "fk_velocity"), "vx"), "chassis.fk_vx")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "fk_velocity"), "vy"), "chassis.fk_vy")
        _append_if(names, field_enabled(schema, ("observations", "chassis", "fk_velocity"), "wz"), "chassis.fk_wz")
    if enabled(schema, ("observations", "chassis", "imu"), False):
        for key in (
            "angular_vel_x",
            "angular_vel_y",
            "angular_vel_z",
            "linear_acc_x",
            "linear_acc_y",
            "linear_acc_z",
        ):
            _append_if(
                names,
                field_enabled(schema, ("observations", "chassis", "imu"), key),
                f"chassis.imu_{key}",
            )

    return names


def schema_action_names(schema: dict) -> list[str]:
    names: list[str] = []

    if enabled(schema, ("actions", "arms", "left"), True) and bool(
        get_in(schema, ("actions", "arms", "left", "positions"), True)
    ):
        names.extend(f"{joint}.pos" for joint in LEFT_JOINT_NAMES)
    if enabled(schema, ("actions", "arms", "right"), True) and bool(
        get_in(schema, ("actions", "arms", "right", "positions"), True)
    ):
        names.extend(f"{joint}.pos" for joint in RIGHT_JOINT_NAMES)

    if enabled(schema, ("actions", "head"), False) and bool(
        get_in(schema, ("actions", "head", "positions"), False)
    ):
        names.extend(f"{joint}.pos" for joint in HEAD_JOINT_NAMES)

    if enabled(schema, ("actions", "lift"), False) and bool(
        get_in(schema, ("actions", "lift", "velocity"), False)
    ):
        names.append(f"{LIFT_JOINT_NAME}.vel")

    if enabled(schema, ("actions", "chassis", "velocity"), False):
        _append_if(names, field_enabled(schema, ("actions", "chassis", "velocity"), "vx"), "chassis.kin_vx")
        _append_if(names, field_enabled(schema, ("actions", "chassis", "velocity"), "vy"), "chassis.kin_vy")
        _append_if(names, field_enabled(schema, ("actions", "chassis", "velocity"), "wz"), "chassis.kin_wz")

    return names


def enabled_image_features(schema: dict) -> set[str]:
    result: set[str] = set()
    cameras = get_in(schema, ("observations", "cameras"), {})
    if not isinstance(cameras, dict):
        return result
    for key, cfg in cameras.items():
        if not isinstance(cfg, dict) or not bool(cfg.get("enabled", False)):
            continue
        if bool(cfg.get("rgb", True)):
            result.add(f"observation.images.{key}")
        if bool(cfg.get("depth", False)):
            result.add(f"observation.images.{key}_depth")
    return result


def candidate_source_names(target: str, column: str) -> list[str]:
    candidates = [target]

    obs_aliases = {
        "chassis.lio_odom_x": ["odom_x"],
        "chassis.lio_odom_y": ["odom_y"],
        "chassis.lio_odom_theta": ["odom_theta"],
        "chassis.lio_vx": ["x.vel", "base_vx", "chassis.kin_vx"],
        "chassis.lio_vy": ["y.vel", "base_vy", "chassis.kin_vy"],
        "chassis.lio_wz": ["theta.vel", "base_wz", "chassis.kin_wz"],
        "chassis.fk_vx": ["x.vel", "base_vx", "chassis.lio_vx"],
        "chassis.fk_vy": ["y.vel", "base_vy", "chassis.lio_vy"],
        "chassis.fk_wz": ["theta.vel", "base_wz", "chassis.lio_wz"],
        "chassis.map_x": ["map_x"],
        "chassis.map_y": ["map_y"],
        "chassis.map_theta": ["map_theta"],
    }
    action_aliases = {
        "chassis.kin_vx": ["x.vel", "base_vx"],
        "chassis.kin_vy": ["y.vel", "base_vy"],
        "chassis.kin_wz": ["theta.vel", "base_wz"],
        "lift_joint.vel": ["lift_joint.vel", "lift_joint.pos"],
    }
    if column == "observation.state":
        candidates.extend(obs_aliases.get(target, []))
    elif column == "action":
        candidates.extend(action_aliases.get(target, []))
    return unique(candidates)


def unique(values: Iterable[str]) -> list[str]:
    seen: set[str] = set()
    out: list[str] = []
    for value in values:
        if value not in seen:
            seen.add(value)
            out.append(value)
    return out


def build_feature_plan(
    *,
    column: str,
    target_names: list[str],
    source_names: list[str],
    allow_missing: bool,
) -> FeaturePlan:
    source_index_by_name = {name: idx for idx, name in enumerate(source_names)}
    indexes: list[int | None] = []
    derived: list[str | None] = []
    missing: list[str] = []

    for target in target_names:
        found_index: int | None = None
        for candidate in candidate_source_names(target, column):
            if candidate in source_index_by_name:
                found_index = source_index_by_name[candidate]
                break
        if found_index is not None:
            indexes.append(found_index)
            derived.append(None)
            continue

        if column == "action" and target in {"chassis.kin_vx", "chassis.kin_vy", "chassis.kin_wz"}:
            indexes.append(None)
            derived.append(target)
            continue

        indexes.append(None)
        derived.append(None)
        if not allow_missing:
            missing.append(target)

    if missing:
        available = ", ".join(source_names)
        raise ValueError(
            f"Cannot build {column}: missing requested field(s) {missing}. "
            f"Available source names: [{available}]"
        )

    return FeaturePlan(names=target_names, source_indexes=indexes, derived=derived)


def build_schema_plan(
    info: dict,
    schema_path: Path,
    schema: dict,
    allow_missing: bool,
    base_derivation_dt: float,
) -> SchemaPlan:
    obs_names = schema_observation_names(schema)
    action_names = schema_action_names(schema)
    if len(set(obs_names)) != len(obs_names):
        raise ValueError(f"Duplicate observation.state names generated by schema: {obs_names}")
    if len(set(action_names)) != len(action_names):
        raise ValueError(f"Duplicate action names generated by schema: {action_names}")
    if not obs_names:
        raise ValueError("Schema produced no scalar observation.state fields")
    if not action_names:
        raise ValueError("Schema produced no action fields")

    source_obs = info["features"]["observation.state"]["names"]
    source_action = info["features"]["action"]["names"]
    requested_images = enabled_image_features(schema)
    missing_images = sorted(requested_images - set(info["features"]))
    if missing_images:
        raise ValueError(
            "Schema enables image feature(s) that are not present in the source dataset: "
            f"{missing_images}. Disable those cameras in the schema or use a dataset that recorded them."
        )

    feature_plans = {
        "observation.state": build_feature_plan(
            column="observation.state",
            target_names=obs_names,
            source_names=source_obs,
            allow_missing=allow_missing,
        ),
        "action": build_feature_plan(
            column="action",
            target_names=action_names,
            source_names=source_action,
            allow_missing=allow_missing,
        ),
    }
    return SchemaPlan(
        schema_path=schema_path,
        schema_name=str(schema.get("schema_name") or schema_path.stem),
        obs_names=obs_names,
        action_names=action_names,
        enabled_images=requested_images,
        feature_plans=feature_plans,
        base_derivation_dt=base_derivation_dt,
    )


def infer_base_derivation_dt(info: dict, override: float | None) -> float:
    if override is not None:
        if override <= 0.0:
            raise ValueError("--base-trajectory-dt must be > 0")
        return float(override)

    future = info.get("openflex_future_odom_action")
    fps = float(info.get("fps") or 0.0)
    if isinstance(future, dict) and fps > 0.0:
        horizon = int(future.get("horizon_frames") or 0)
        if horizon > 0:
            return float(horizon) / fps
    return BASE_TRAJECTORY_DT


def derive_action_velocity(
    target_name: str,
    *,
    actions: np.ndarray,
    action_names: list[str],
    states: np.ndarray,
    state_names: list[str],
    base_trajectory_dt: float,
) -> np.ndarray | None:
    axis = {"chassis.kin_vx": "vx", "chassis.kin_vy": "vy", "chassis.kin_wz": "wz"}[target_name]
    action_index = {name: idx for idx, name in enumerate(action_names)}
    state_index = {name: idx for idx, name in enumerate(state_names)}

    if {"base_target_x", "base_target_y", "base_target_theta"}.issubset(action_index) and STATE_ODOM_NAMES[0] in state_index:
        return velocity_from_pose_target(
            actions=actions,
            action_index=action_index,
            states=states,
            state_index=state_index,
            axis=axis,
            dt=base_trajectory_dt,
        )

    if {"base_path_00_x", "base_path_00_y", "base_path_00_theta"}.issubset(action_index) and STATE_ODOM_NAMES[0] in state_index:
        return velocity_from_path_action(
            actions=actions,
            action_index=action_index,
            states=states,
            state_index=state_index,
            axis=axis,
            dt=base_trajectory_dt,
            coordinate_mode="episode_local",
        )

    if {"base_path_00_dx", "base_path_00_dy", "base_path_00_dtheta"}.issubset(action_index):
        return velocity_from_path_action(
            actions=actions,
            action_index=action_index,
            states=states,
            state_index=state_index,
            axis=axis,
            dt=base_trajectory_dt,
            coordinate_mode="base_delta",
        )

    return None


def velocity_from_pose_target(
    *,
    actions: np.ndarray,
    action_index: dict[str, int],
    states: np.ndarray,
    state_index: dict[str, int],
    axis: str,
    dt: float,
) -> np.ndarray:
    x0 = states[:, state_index["odom_x"]]
    y0 = states[:, state_index["odom_y"]]
    theta0 = states[:, state_index["odom_theta"]]
    x1 = actions[:, action_index["base_target_x"]]
    y1 = actions[:, action_index["base_target_y"]]
    theta1 = actions[:, action_index["base_target_theta"]]
    return body_velocity_between_poses(x0, y0, theta0, x1, y1, theta1, axis=axis, dt=dt)


def velocity_from_path_action(
    *,
    actions: np.ndarray,
    action_index: dict[str, int],
    states: np.ndarray,
    state_index: dict[str, int],
    axis: str,
    dt: float,
    coordinate_mode: str,
) -> np.ndarray:
    if coordinate_mode == "base_delta":
        x0 = np.zeros(actions.shape[0], dtype=np.float32)
        y0 = np.zeros(actions.shape[0], dtype=np.float32)
        theta0 = np.zeros(actions.shape[0], dtype=np.float32)
        x1 = actions[:, action_index["base_path_00_dx"]]
        y1 = actions[:, action_index["base_path_00_dy"]]
        theta1 = actions[:, action_index["base_path_00_dtheta"]]
    else:
        x0 = states[:, state_index["odom_x"]]
        y0 = states[:, state_index["odom_y"]]
        theta0 = states[:, state_index["odom_theta"]]
        x1 = actions[:, action_index["base_path_00_x"]]
        y1 = actions[:, action_index["base_path_00_y"]]
        theta1 = actions[:, action_index["base_path_00_theta"]]
    return body_velocity_between_poses(x0, y0, theta0, x1, y1, theta1, axis=axis, dt=dt)


def body_velocity_between_poses(
    x0: np.ndarray,
    y0: np.ndarray,
    theta0: np.ndarray,
    x1: np.ndarray,
    y1: np.ndarray,
    theta1: np.ndarray,
    *,
    axis: str,
    dt: float,
) -> np.ndarray:
    if dt <= 0.0:
        raise ValueError("--base-trajectory-dt must be > 0")
    dx_world = np.asarray(x1 - x0, dtype=np.float32)
    dy_world = np.asarray(y1 - y0, dtype=np.float32)
    cos_t = np.cos(theta0)
    sin_t = np.sin(theta0)
    vx = (cos_t * dx_world + sin_t * dy_world) / dt
    vy = (-sin_t * dx_world + cos_t * dy_world) / dt
    wz = normalize_angle(np.asarray(theta1 - theta0, dtype=np.float32)) / dt
    if axis == "vx":
        return vx.astype(np.float32)
    if axis == "vy":
        return vy.astype(np.float32)
    return wz.astype(np.float32)


def apply_feature_plan(
    *,
    source_values: np.ndarray,
    plan: FeaturePlan,
    source_actions: np.ndarray,
    action_names: list[str],
    source_states: np.ndarray,
    state_names: list[str],
    base_trajectory_dt: float,
    allow_missing: bool,
) -> np.ndarray:
    output = np.zeros((source_values.shape[0], len(plan.names)), dtype=np.float32)
    for out_idx, (source_idx, derived_name) in enumerate(zip(plan.source_indexes, plan.derived)):
        if source_idx is not None:
            output[:, out_idx] = source_values[:, source_idx].astype(np.float32)
            continue

        if derived_name is not None:
            derived = derive_action_velocity(
                derived_name,
                actions=source_actions,
                action_names=action_names,
                states=source_states,
                state_names=state_names,
                base_trajectory_dt=base_trajectory_dt,
            )
            if derived is not None:
                output[:, out_idx] = derived
                continue

        if not allow_missing:
            raise ValueError(f"Cannot derive requested field {plan.names[out_idx]}")
    return output


def rewrite_schema_data_file(
    path: Path,
    *,
    plan: SchemaPlan,
    info: dict,
    base_trajectory_dt: float,
    allow_missing: bool,
) -> tuple[dict[str, np.ndarray], dict[int, dict[str, np.ndarray]]]:
    table = pq.read_table(path)
    source_actions = np.asarray(table["action"].to_pylist(), dtype=np.float32)
    source_states = np.asarray(table["observation.state"].to_pylist(), dtype=np.float32)
    episodes = np.asarray(table["episode_index"].to_pylist(), dtype=np.int64)
    source_action_names = info["features"]["action"]["names"]
    source_state_names = info["features"]["observation.state"]["names"]

    converted: dict[str, np.ndarray] = {
        "observation.state": apply_feature_plan(
            source_values=source_states,
            plan=plan.feature_plans["observation.state"],
            source_actions=source_actions,
            action_names=source_action_names,
            source_states=source_states,
            state_names=source_state_names,
            base_trajectory_dt=base_trajectory_dt,
            allow_missing=allow_missing,
        ),
        "action": apply_feature_plan(
            source_values=source_actions,
            plan=plan.feature_plans["action"],
            source_actions=source_actions,
            action_names=source_action_names,
            source_states=source_states,
            state_names=source_state_names,
            base_trajectory_dt=base_trajectory_dt,
            allow_missing=allow_missing,
        ),
    }

    columns = []
    column_names = []
    for name in table.column_names:
        if name in converted:
            columns.append(fixed_size_list_array(converted[name]))
            column_names.append(name)
        else:
            columns.append(table[name])
            column_names.append(name)

    new_table = pa.table(columns, names=column_names)
    new_table = new_table.replace_schema_metadata(
        make_hf_metadata_from_columns(
            new_table,
            {
                "observation.state": converted["observation.state"].shape[1],
                "action": converted["action"].shape[1],
            },
        )
    )
    pq.write_table(new_table, path)

    per_episode: dict[int, dict[str, np.ndarray]] = {}
    for episode in np.unique(episodes):
        idxs = np.flatnonzero(episodes == episode)
        per_episode[int(episode)] = {
            "observation.state": converted["observation.state"][idxs],
            "action": converted["action"][idxs],
        }
    return converted, per_episode


def filter_info_features(info: dict, plan: SchemaPlan) -> dict:
    info = json.loads(json.dumps(info))
    old_features = info["features"]
    new_features: dict[str, Any] = {}
    for name, feature in old_features.items():
        if name == "observation.state":
            new_feature = dict(feature)
            new_feature["names"] = list(plan.obs_names)
            new_feature["shape"] = [len(plan.obs_names)]
            new_features[name] = new_feature
        elif name == "action":
            new_feature = dict(feature)
            new_feature["names"] = list(plan.action_names)
            new_feature["shape"] = [len(plan.action_names)]
            new_features[name] = new_feature
        elif name.startswith("observation.images."):
            if name in plan.enabled_images:
                new_features[name] = feature
        else:
            new_features[name] = feature
    info["features"] = new_features
    info.setdefault("openflex_schema_conversion", {})
    info["openflex_schema_conversion"].update(
        {
            "schema_name": plan.schema_name,
            "schema_config": str(plan.schema_path),
            "converted_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "base_derivation_dt": float(plan.base_derivation_dt),
            "observation_state_names": list(plan.obs_names),
            "action_names": list(plan.action_names),
            "enabled_image_features": sorted(plan.enabled_images),
        }
    )
    return info


def filter_global_stats(dataset: Path, features: dict[str, Any], updates: dict[str, np.ndarray]) -> None:
    path = dataset / "meta" / "stats.json"
    if not path.exists():
        return
    stats = read_json(path)
    for key in list(stats.keys()):
        if key not in features:
            del stats[key]
    for key, values in updates.items():
        stats[key] = compute_stats(values)
    write_json(path, stats)


def filter_episode_tables(dataset: Path, features: dict[str, Any]) -> None:
    keep_stat_prefixes = {f"stats/{name}/" for name in features}
    keep_video_prefixes = {f"videos/{name}/" for name in features if name.startswith("observation.images.")}
    always_keep = {
        "episode_index",
        "tasks",
        "length",
        "data/chunk_index",
        "data/file_index",
        "dataset_from_index",
        "dataset_to_index",
        "meta/episodes/chunk_index",
        "meta/episodes/file_index",
    }
    for path in sorted((dataset / "meta" / "episodes").glob("chunk-*/file-*.parquet")):
        table = pq.read_table(path)
        columns = []
        names = []
        for name in table.column_names:
            if (
                name in always_keep
                or any(name.startswith(prefix) for prefix in keep_stat_prefixes)
                or any(name.startswith(prefix) for prefix in keep_video_prefixes)
            ):
                columns.append(table[name])
                names.append(name)
        pq.write_table(pa.table(columns, names=names), path)


def convert_future_odom(args: argparse.Namespace) -> int:
    if args.horizon < 0:
        raise ValueError("--horizon must be >= 0")
    dataset = prepare_dataset(args)
    info = load_info(dataset)
    odom_slice = odom_slice_from_info(info)
    action_dim = args.arm_head_dims + 3

    if args.dry_run:
        print("dry-run future-odom conversion")
        print(f"dataset: {dataset}")
        print(f"action_dim: {action_dim}")
        print(f"horizon: {args.horizon}")
        return 0

    all_actions = []
    per_episode: dict[int, dict[str, np.ndarray]] = {}
    for path in sorted((dataset / "data").glob("chunk-*/file-*.parquet")):
        actions, file_per_episode = rewrite_future_odom_data_file(
            path,
            arm_head_dims=args.arm_head_dims,
            horizon=args.horizon,
            odom_slice=odom_slice,
        )
        all_actions.append(actions)
        for ep, values in file_per_episode.items():
            per_episode[ep] = {"action": values}
        print(f"converted {path.relative_to(dataset)} rows={actions.shape[0]} action_dim={actions.shape[1]}")

    if not all_actions:
        raise FileNotFoundError(f"No parquet files under {dataset / 'data'}")

    all_actions_arr = np.concatenate(all_actions, axis=0)
    update_future_odom_info(
        dataset,
        arm_head_dims=args.arm_head_dims,
        action_dim=action_dim,
        horizon=args.horizon,
    )
    update_global_stats(dataset, {"action": all_actions_arr})
    update_episode_stats(dataset, per_episode)
    print(f"done dataset={dataset} rows={all_actions_arr.shape[0]} action_dim={action_dim} horizon={args.horizon}")
    return 0


def convert_schema(args: argparse.Namespace) -> int:
    dataset = prepare_dataset(args)
    info = load_info(dataset)
    schema_path, schema = load_schema(args.schema_config)
    base_derivation_dt = infer_base_derivation_dt(info, args.base_trajectory_dt)
    plan = build_schema_plan(info, schema_path, schema, args.allow_missing, base_derivation_dt)

    print(f"schema: {plan.schema_name} ({plan.schema_path})")
    print(f"observation.state dim: {len(info['features']['observation.state']['names'])} -> {len(plan.obs_names)}")
    print(f"action dim: {len(info['features']['action']['names'])} -> {len(plan.action_names)}")
    print(f"base derivation dt: {plan.base_derivation_dt:.6f}s")
    print(f"enabled images: {', '.join(sorted(plan.enabled_images)) or '(none)'}")
    print("observation.state names:")
    for name in plan.obs_names:
        print(f"  - {name}")
    print("action names:")
    for name in plan.action_names:
        print(f"  - {name}")

    if args.dry_run:
        print("dry-run only; no files written")
        return 0

    all_values: dict[str, list[np.ndarray]] = {"observation.state": [], "action": []}
    per_episode: dict[int, dict[str, np.ndarray]] = {}
    for path in sorted((dataset / "data").glob("chunk-*/file-*.parquet")):
        converted, file_per_episode = rewrite_schema_data_file(
            path,
            plan=plan,
            info=info,
            base_trajectory_dt=plan.base_derivation_dt,
            allow_missing=args.allow_missing,
        )
        for key, values in converted.items():
            all_values[key].append(values)
        per_episode.update(file_per_episode)
        print(
            f"converted {path.relative_to(dataset)} "
            f"rows={converted['action'].shape[0]} "
            f"obs_dim={converted['observation.state'].shape[1]} "
            f"action_dim={converted['action'].shape[1]}"
        )

    if not all_values["action"]:
        raise FileNotFoundError(f"No parquet files under {dataset / 'data'}")

    all_arrays = {key: np.concatenate(values, axis=0) for key, values in all_values.items()}
    new_info = filter_info_features(info, plan)
    write_json(dataset / "meta" / "info.json", new_info)
    filter_global_stats(dataset, new_info["features"], all_arrays)
    filter_episode_tables(dataset, new_info["features"])
    update_episode_stats(dataset, per_episode)
    print(
        f"done dataset={dataset} rows={all_arrays['action'].shape[0]} "
        f"obs_dim={all_arrays['observation.state'].shape[1]} "
        f"action_dim={all_arrays['action'].shape[1]}"
    )
    return 0


def main() -> int:
    args = parse_args()
    if args.schema_config:
        return convert_schema(args)
    return convert_future_odom(args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BrokenPipeError:
        raise SystemExit(1)
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        raise SystemExit(2)
