#!/usr/bin/env python3
"""Tests for OpenFlex inference wrapper async policy environment defaults."""

from __future__ import annotations

import importlib.util
from pathlib import Path


OPENFLEX_VLA_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = OPENFLEX_VLA_DIR.parents[1]
SCRIPTS_DIR = OPENFLEX_VLA_DIR / "lerobot_scripts"
WRAPPER_PATHS = (
    SCRIPTS_DIR / "lerobot-infer-openflex.py",
    SCRIPTS_DIR / "lerobot-infer-openflex-pi05.py",
)


def _load_wrapper(path: Path):
    module_name = "openflex_infer_wrapper_" + "_".join(path.relative_to(WORKSPACE_ROOT).parts)
    module_name = module_name.replace("-", "_").replace(".", "_")
    spec = importlib.util.spec_from_file_location(module_name, path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_wrappers_do_not_enable_async_policy_by_default(monkeypatch) -> None:
    monkeypatch.delenv("OPENFLEX_ASYNC_POLICY", raising=False)
    monkeypatch.delenv("OPENFLEX_ASYNC_POLICY_EXECUTE_STEPS", raising=False)

    for wrapper_path in WRAPPER_PATHS:
        wrapper = _load_wrapper(wrapper_path)
        env = wrapper._env_with_openflex_paths(WORKSPACE_ROOT)

        assert "OPENFLEX_ASYNC_POLICY" not in env, wrapper_path
        assert "OPENFLEX_ASYNC_POLICY_EXECUTE_STEPS" not in env, wrapper_path


def test_wrappers_preserve_explicit_async_policy_env(monkeypatch) -> None:
    monkeypatch.setenv("OPENFLEX_ASYNC_POLICY", "1")
    monkeypatch.setenv("OPENFLEX_ASYNC_POLICY_EXECUTE_STEPS", "25")

    for wrapper_path in WRAPPER_PATHS:
        wrapper = _load_wrapper(wrapper_path)
        env = wrapper._env_with_openflex_paths(WORKSPACE_ROOT)

        assert env["OPENFLEX_ASYNC_POLICY"] == "1", wrapper_path
        assert env["OPENFLEX_ASYNC_POLICY_EXECUTE_STEPS"] == "25", wrapper_path
