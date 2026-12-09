"""Modular UR3 + Geomagic Touch teleoperation v2 (no ROS/hardware imported at module import time)."""

__version__ = "2.3.1"

from .config import (
    CalibrationManifest,
    ControlConfig,
    IDENTITY_ROT_3X3,
    MappingConfig,
    OMNI_STATE_ROT_TO_MAP_BASIS,
    TcpOffset,
    UR_JOINT_NAMES,
    TOUCH_JOINT_NAMES,
)

__all__ = [
    "CalibrationManifest",
    "ControlConfig",
    "IDENTITY_ROT_3X3",
    "MappingConfig",
    "OMNI_STATE_ROT_TO_MAP_BASIS",
    "TcpOffset",
    "UR_JOINT_NAMES",
    "TOUCH_JOINT_NAMES",
]
