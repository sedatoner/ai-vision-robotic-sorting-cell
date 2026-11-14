"""Configuration and logging helpers shared by all Webots controllers.

Controllers run with their own folder as working directory, so the
repository root is located by walking up until ``config.yaml`` is found.
"""

from __future__ import annotations

import logging
from functools import lru_cache
from pathlib import Path
from typing import Any

import yaml

CONFIG_FILE_NAME = "config.yaml"


def find_repo_root(start: Path | None = None) -> Path:
    """Return the first parent directory of *start* that contains config.yaml."""
    current = (start or Path(__file__)).resolve()
    for directory in [current, *current.parents]:
        if (directory / CONFIG_FILE_NAME).is_file():
            return directory
    raise FileNotFoundError(f"{CONFIG_FILE_NAME} not found above {current}")


@lru_cache(maxsize=1)
def load_config(path: str | None = None) -> dict[str, Any]:
    """Load and cache the YAML configuration."""
    config_path = Path(path) if path else find_repo_root() / CONFIG_FILE_NAME
    with config_path.open(encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def setup_logging(name: str) -> logging.Logger:
    """Configure root logging from config.yaml and return a named logger."""
    log_cfg = load_config().get("logging", {})
    logging.basicConfig(
        level=log_cfg.get("level", "INFO"),
        format=log_cfg.get("format", "%(asctime)s [%(name)s] %(levelname)s: %(message)s"),
    )
    return logging.getLogger(name)
