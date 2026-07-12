from __future__ import annotations

from copy import deepcopy
import os
from pathlib import Path
from typing import Any

import yaml


Schema = dict[str, Any]
SCHEMA_CONFIG_ENV = "OPENFLEX_SCHEMA_CONFIG"
CameraConfigData = dict[str, Any]
CAMERA_CONFIG_ENV = "OPENFLEX_CAMERA_CONFIG"


def _package_dir() -> Path:
    return Path(__file__).resolve().parent


def _openflex_vla_dir() -> Path:
    return Path(__file__).resolve().parents[2]


def _shared_schema_dir() -> Path:
    return _openflex_vla_dir() / "config" / "schemas"


def _shared_camera_config_dir() -> Path:
    return _openflex_vla_dir() / "config" / "cameras"


def _schema_path_candidates(path: Path) -> list[Path]:
    names = [path]
    if path.suffix not in {".yaml", ".yml"}:
        names.extend([path.with_suffix(".yaml"), path.with_suffix(".yml")])

    candidates: list[Path] = []
    for item in names:
        if item.is_absolute():
            candidates.append(item)
        else:
            candidates.extend([
                Path.cwd() / item,
                _shared_schema_dir() / item,
                _package_dir() / "schemas" / item,
            ])
    return candidates


def _camera_config_path_candidates(path: Path) -> list[Path]:
    names = [path]
    if path.suffix not in {".yaml", ".yml"}:
        names.extend([path.with_suffix(".yaml"), path.with_suffix(".yml")])

    candidates: list[Path] = []
    for item in names:
        if item.is_absolute():
            candidates.append(item)
        else:
            candidates.extend([
                Path.cwd() / item,
                _shared_camera_config_dir() / item,
                _package_dir() / "cameras" / item,
            ])
    return candidates


def resolve_schema_path(path: str | None) -> Path | None:
    if not path:
        return None

    schema_path = Path(path).expanduser()
    for candidate in _schema_path_candidates(schema_path):
        if candidate.exists():
            return candidate.resolve()
    return _schema_path_candidates(schema_path)[0].resolve()


def resolve_camera_config_path(path: str | None) -> Path | None:
    if not path:
        path = "cameras_config.yaml"

    camera_config_path = Path(path).expanduser()
    for candidate in _camera_config_path_candidates(camera_config_path):
        if candidate.exists():
            return candidate.resolve()
    return _camera_config_path_candidates(camera_config_path)[0].resolve()


def resolve_schema_config(config_value: str | None) -> str | None:
    value = config_value or os.environ.get(SCHEMA_CONFIG_ENV)
    if value is None:
        return None
    value = str(value).strip()
    return value or None


def resolve_camera_config(config_value: str | None) -> str | None:
    value = config_value or os.environ.get(CAMERA_CONFIG_ENV)
    if value is None:
        return str(resolve_camera_config_path(None))
    value = str(value).strip()
    if not value:
        return str(resolve_camera_config_path(None))
    if value.lower() in {"none", "null", "false"}:
        return None
    return value


def load_schema(path: str | None) -> Schema | None:
    schema_path = resolve_schema_path(resolve_schema_config(path))
    if schema_path is None:
        return None
    if not schema_path.exists():
        raise FileNotFoundError(f"OpenFlex schema_config does not exist: {schema_path}")

    with schema_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"OpenFlex schema_config must contain a YAML mapping: {schema_path}")
    version = int(data.get("version", 1))
    if version != 1:
        raise ValueError(f"Unsupported OpenFlex schema version {version}; expected 1")

    data = deepcopy(data)
    data["_schema_path"] = str(schema_path)
    return data


def load_camera_config(path: str | None) -> CameraConfigData | None:
    resolved = resolve_camera_config(path)
    if resolved is None:
        return None
    camera_config_path = resolve_camera_config_path(resolved)
    if camera_config_path is None:
        return None
    if not camera_config_path.exists():
        raise FileNotFoundError(f"OpenFlex camera_config does not exist: {camera_config_path}")

    with camera_config_path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"OpenFlex camera_config must contain a YAML mapping: {camera_config_path}")
    version = int(data.get("version", 1))
    if version != 1:
        raise ValueError(f"Unsupported OpenFlex camera_config version {version}; expected 1")

    data = deepcopy(data)
    data["_camera_config_path"] = str(camera_config_path)
    return data


def schema_name(schema: Schema | None) -> str | None:
    value = get_in(schema, ("schema_name",), None)
    return str(value) if value is not None else None


def get_in(schema: Schema | None, path: tuple[str, ...], default: Any = None) -> Any:
    if schema is None:
        return default
    value: Any = schema
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return value


def enabled(schema: Schema | None, path: tuple[str, ...], default: bool = False) -> bool:
    value = get_in(schema, path + ("enabled",), default)
    return bool(value)


def field_enabled(
    schema: Schema | None,
    path: tuple[str, ...],
    field: str,
    default: bool = False,
) -> bool:
    value = get_in(schema, path + ("fields", field), default)
    return bool(value)


def any_field_enabled(
    schema: Schema | None,
    path: tuple[str, ...],
    fields: tuple[str, ...],
    default: bool = False,
) -> bool:
    return any(field_enabled(schema, path, field, default) for field in fields)


def camera_schema(schema: Schema | None) -> dict[str, Any]:
    cameras = get_in(schema, ("observations", "cameras"), {})
    if not isinstance(cameras, dict):
        return {}
    return cameras


def camera_config_cameras(camera_config: CameraConfigData | None) -> dict[str, Any]:
    cameras = get_in(camera_config, ("cameras",), {})
    if not isinstance(cameras, dict):
        return {}
    return cameras


def schema_path(schema: Schema | None) -> str | None:
    value = get_in(schema, ("_schema_path",), None)
    return str(value) if value is not None else None


def camera_config_path(camera_config: CameraConfigData | None) -> str | None:
    value = get_in(camera_config, ("_camera_config_path",), None)
    return str(value) if value is not None else None
