"""YAML configuration loader for Dock Server."""

from pathlib import Path
from typing import Any, Dict
import yaml


CONFIG_DIR = Path(__file__).resolve().parent / "config"


def load_yaml(path: Path) -> Dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def load_all_configs(config_dir: Path = CONFIG_DIR) -> Dict[str, Any]:
    return {
        "intrinsics": load_yaml(config_dir / "camera_intrinsics.yaml"),
        "homography": load_yaml(config_dir / "floor_homography.yaml"),
        "rover": load_yaml(config_dir / "rover_params.yaml"),
    }
