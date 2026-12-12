"""Loads config.yaml and the calibration files it points to.

All paths in config.yaml are relative to the laptop folder, so the programs
work no matter which folder they are started from.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import yaml

LAPTOP_DIR = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = LAPTOP_DIR / "config.yaml"


class ConfigError(RuntimeError):
    """A setting is missing or still has its placeholder value."""


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    path = Path(path) if path else DEFAULT_CONFIG
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    cfg["_path"] = str(path)
    return cfg


def resolve(path: str | Path) -> Path:
    """Turns a path from config.yaml into an absolute path."""
    p = Path(path)
    return p if p.is_absolute() else LAPTOP_DIR / p


def load_json(path: str | Path) -> Any:
    with open(resolve(path), "r", encoding="utf-8") as f:
        return json.load(f)


def save_json(path: str | Path, data: Any) -> Path:
    p = resolve(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    return p


def require(value: Any, name: str, hint: str) -> Any:
    """Stops with a clear message if a MEASURE value has not been filled in."""
    if value in (None, 0, "", []):
        raise ConfigError(f"'{name}' is not set in config.yaml. {hint}")
    return value
