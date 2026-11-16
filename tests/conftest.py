"""Pytest setup: make the Webots helper library and ai/ importable without Webots."""

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))
sys.path.insert(0, str(REPO_ROOT))
