"""Resolve recording roots without loading ROS, cameras or robot connections."""
import os
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def resolve_data_root(save_path=None):
    """CLI/programmatic path > UR3_DATA_DIR > project/data; expand user paths."""
    selected = save_path or os.environ.get('UR3_DATA_DIR') or PROJECT_ROOT / 'data'
    return Path(selected).expanduser().resolve()
