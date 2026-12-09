#!/usr/bin/env python3
"""Show parameter form first; only the explicit start button launches the existing PAUSED runner."""
import os
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from teleop_v2.desktop_preview import check_desktop_environment
from teleop_v2.parameter_form import show_parameter_form, start_selection


def main():
    check_desktop_environment()
    selection=show_parameter_form(camera_mode=os.environ.get("UR3_CAMERA_MODE","auto"),
        scene_camera=os.environ.get("UR3_CAMERA_0",""),wrist_camera=os.environ.get("UR3_CAMERA_1",""))
    if selection is None:
        print("已取消参数设置，未打开相机或机器人连接。",flush=True)
        return 0
    return start_selection(selection,ROOT)


if __name__=="__main__":
    raise SystemExit(main())
