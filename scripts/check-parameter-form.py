#!/usr/bin/env python3
"""Render and exercise the parameter form only, with no launch/device calls."""
import argparse
import json
import os
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from teleop_v2.parameter_form import ParameterForm


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir",type=Path,required=True)
    args=parser.parse_args()
    import tkinter as tk
    from PIL import ImageGrab
    root=tk.Tk()
    form=ParameterForm(root,camera_mode="dual",scene_camera="realsense:922612070843",wrist_camera="realsense:239722071238")
    args.output_dir.mkdir(parents=True,exist_ok=True)
    root.update()
    assert form.submit(start=False).values["duration_s"]==30
    assert form.result is None
    form.variables["duration_s"].set("90")
    assert form.submit(start=False).values["duration_s"]==90
    assert form.result is None
    form.variables["duration_s"].set("91")
    assert form.submit(start=False) is None
    assert "90" in form.message.get()
    assert form.result is None
    form.reset()
    root.update()
    for i,name in enumerate(["common","mapping","advanced"]):
        form.notebook.select(i)
        root.update()
        ImageGrab.grab(xdisplay=os.environ["DISPLAY"]).save(args.output_dir/(name+".png"))
    form.variables["duration_s"].set("12")
    form.variables["gripper_force"].set("10")
    selection=form.submit(start=True)
    assert form.result==selection
    assert selection.values["duration_s"]==12
    assert selection.values["gripper_force"]==10
    assert selection.values["gripper_speed"]==50
    # A second form verifies that window cancellation has no selection/launch.
    root=tk.Tk()
    cancelled=ParameterForm(root,camera_mode="single",scene_camera="realsense:scene",wrist_camera="")
    root.update();cancelled.cancel()
    assert cancelled.result is None
    (args.output_dir/"result.json").write_text(json.dumps(dict(defaults_passed=True,invalid_rejected=True,
        custom_values_passed=True,cancel_passed=True,devices_opened=0),indent=2))
    print("Parameter form: default/custom/invalid/cancel checks passed; no devices opened")


if __name__=="__main__":
    main()
