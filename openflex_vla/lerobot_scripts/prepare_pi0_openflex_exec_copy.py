#!/usr/bin/env python3
"""Prepare a PI0 checkpoint execution copy without dropping training config.

This script never edits the source checkpoint. It creates or refreshes a
separate execution directory, hard-linking large weight files when possible.
JSON files are preserved, except for an optional tokenizer path configuration
when the saved path is not present on this machine.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path
from typing import Any


def _default_target(source: Path) -> Path:
    return source.with_name(f"{source.name}_openflex_exec")


def _copy_or_link_file(source: Path, target: Path, *, force: bool) -> None:
    if target.exists():
        if target.stat().st_size == source.stat().st_size and not force:
            return
        if not force:
            raise FileExistsError(
                f"{target} already exists and differs from {source}; pass --force to replace it"
            )
        target.unlink()

    try:
        os.link(source, target)
    except OSError:
        shutil.copy2(source, target)


def _load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError(f"{path} must contain a JSON object")
    return data


def _write_json(path: Path, data: dict[str, Any]) -> None:
    with path.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=4)
        f.write("\n")


def _find_tokenizer_step(preprocessor: dict[str, Any]) -> dict[str, Any] | None:
    steps = preprocessor.get("steps")
    if not isinstance(steps, list):
        return None
    for step in steps:
        if not isinstance(step, dict):
            continue
        if step.get("registry_name") == "tokenizer_processor":
            config = step.get("config")
            if isinstance(config, dict):
                return config
    return None


def _tokenizer_candidates() -> list[Path]:
    candidates: list[Path] = []
    env_path = os.environ.get("PI0_TOKENIZER_PATH")
    if env_path:
        candidates.append(Path(env_path).expanduser())

    candidates.extend(
        [
            Path("/home/openarmx/models/google-paligemma-3b-pt-224"),
            Path("/home/openarmx/models/paligemma-3b-pt-224"),
            Path("/home/tt_user/models/google-paligemma-3b-pt-224"),
        ]
    )

    hub_root = Path.home() / ".cache" / "huggingface" / "hub"
    snapshot_root = hub_root / "models--google--paligemma-3b-pt-224" / "snapshots"
    if snapshot_root.exists():
        candidates.extend(sorted(path for path in snapshot_root.iterdir() if path.is_dir()))

    seen: set[Path] = set()
    unique: list[Path] = []
    for path in candidates:
        resolved = path.expanduser()
        if resolved in seen:
            continue
        seen.add(resolved)
        unique.append(resolved)
    return unique


def _resolve_tokenizer_path(raw: str | None) -> Path | None:
    if raw is None or raw.strip() == "":
        return None
    if raw.strip().lower() == "auto":
        for candidate in _tokenizer_candidates():
            if candidate.exists():
                return candidate
        return None
    return Path(raw).expanduser()


def _prepare_json_files(source: Path, target: Path, *, tokenizer_path: Path | None) -> dict[str, Any]:
    report: dict[str, Any] = {"preserved_training_fields": True, "tokenizer": None}

    shutil.copy2(source / "config.json", target / "config.json")

    train_config_path = source / "train_config.json"
    if train_config_path.exists():
        shutil.copy2(train_config_path, target / "train_config.json")

    preprocessor_path = source / "policy_preprocessor.json"
    if preprocessor_path.exists():
        preprocessor = _load_json(preprocessor_path)
        tokenizer_config = _find_tokenizer_step(preprocessor)
        if tokenizer_config is not None:
            original = tokenizer_config.get("tokenizer_name")
            selected = str(tokenizer_path) if tokenizer_path is not None else original
            if tokenizer_path is not None:
                tokenizer_config["tokenizer_name"] = str(tokenizer_path)
            report["tokenizer"] = {"original": original, "selected": selected}
        _write_json(target / "policy_preprocessor.json", preprocessor)

    postprocessor_path = source / "policy_postprocessor.json"
    if postprocessor_path.exists():
        shutil.copy2(postprocessor_path, target / "policy_postprocessor.json")

    with (target / "openflex_exec_copy_report.json").open("w", encoding="utf-8") as f:
        json.dump(report, f, indent=4)
        f.write("\n")

    return report


def prepare_exec_copy(
    source: Path,
    target: Path,
    *,
    force: bool,
    tokenizer_path: Path | None,
) -> dict[str, Any]:
    source = source.expanduser().resolve()
    target = target.expanduser()

    if not source.is_dir():
        raise NotADirectoryError(f"Source checkpoint directory does not exist: {source}")
    if not (source / "config.json").is_file():
        raise FileNotFoundError(f"Missing config.json in {source}")

    target.mkdir(parents=True, exist_ok=True)

    for item in source.iterdir():
        if not item.is_file():
            continue
        if item.suffix == ".json":
            continue
        _copy_or_link_file(item, target / item.name, force=force)

    report = _prepare_json_files(source, target, tokenizer_path=tokenizer_path)
    report["source"] = str(source)
    report["target"] = str(target.resolve())
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="Create an OpenFlex PI0 execution checkpoint copy")
    parser.add_argument("--source", required=True, help="Original pretrained_model directory")
    parser.add_argument(
        "--target",
        default=None,
        help="Execution copy directory. Defaults to SOURCE_openflex_exec.",
    )
    parser.add_argument(
        "--tokenizer_path",
        default=None,
        help="Optional local tokenizer path. Use 'auto' to use PI0_TOKENIZER_PATH or known local candidates.",
    )
    parser.add_argument("--force", action="store_true", help="Replace differing files in the target copy")
    args = parser.parse_args()

    source = Path(args.source)
    target = Path(args.target).expanduser() if args.target else _default_target(source.expanduser())
    tokenizer_path = _resolve_tokenizer_path(args.tokenizer_path)

    if args.tokenizer_path and tokenizer_path is None:
        print(
            "No local tokenizer found for --tokenizer_path=auto. "
            "Set PI0_TOKENIZER_PATH or pass --tokenizer_path=/path/to/google-paligemma-3b-pt-224.",
            file=sys.stderr,
        )
        return 2
    if tokenizer_path is not None and not tokenizer_path.exists():
        print(f"Tokenizer path does not exist: {tokenizer_path}", file=sys.stderr)
        return 2

    report = prepare_exec_copy(source, target, force=args.force, tokenizer_path=tokenizer_path)
    print("Prepared PI0 execution checkpoint copy:")
    print(f"  source: {report['source']}")
    print(f"  target: {report['target']}")
    print("  preserved training config fields: true")
    tokenizer = report.get("tokenizer")
    if tokenizer:
        print(f"  tokenizer: {tokenizer['selected']}")
        selected = tokenizer.get("selected")
        if isinstance(selected, str) and selected.startswith("/") and not Path(selected).exists():
            print(
                "  warning: tokenizer path does not exist; pass --tokenizer_path or set PI0_TOKENIZER_PATH",
                file=sys.stderr,
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
