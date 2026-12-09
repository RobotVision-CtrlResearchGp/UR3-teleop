#!/usr/bin/env python3
"""Native-window smoke check with synthetic images only. No hardware, ROS, HTTP or browser."""
import argparse
import os
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from teleop_v2.desktop_preview import DesktopPreview
from teleop_v2.io_workers import CameraFrameRef


class FakeCameraHub:
    def __init__(self,count):self.count=count
    def metadata(self):return [{"name":f"camera_{i}"} for i in range(self.count)]
    def snapshot_refs(self,stale_s):
        refs={}
        for i in range(self.count):
            image=np.zeros((360,640,3),dtype=np.uint8)
            image[:,:,i]=180
            image[90:270,180:460,1]=140
            image.setflags(write=False)
            name=f"camera_{i}"
            refs[name]=CameraFrameRef(name,image,None,time.time(),time.monotonic(),1)
        return refs


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cameras",type=int,choices=(1,2),default=2)
    parser.add_argument("--screenshot",type=Path,required=True)
    args=parser.parse_args()
    status=lambda:dict(state="PAUSED",epoch=0,capturing=False,enqueued_frames=0,episode=-1)
    feedback=lambda:dict(record_monotonic=time.monotonic(),actual_q=[0.,-.8,1.6,-2.4,-1.5,0.])
    preview=DesktopPreview(cameras=FakeCameraHub(args.cameras),status=status,feedback=feedback)
    try:
        preview.start()
        time.sleep(1.)
        if not preview.process.is_alive():raise RuntimeError("Preview process exited before capture")
        from PIL import ImageGrab
        image=ImageGrab.grab(xdisplay=os.environ["DISPLAY"])
        pixels=np.asarray(image)
        if np.count_nonzero(pixels[:,:,:3].max(axis=2)>120)<20000:
            raise RuntimeError("Native window did not render the known bright synthetic camera frames")
        args.screenshot.parent.mkdir(parents=True,exist_ok=True)
        image.save(args.screenshot)
    finally:preview.close()
    assert not preview.process.is_alive(),"Display process did not exit"
    print(f"Native {args.cameras}-camera window rendered and closed; screenshot={args.screenshot}")


if __name__=="__main__":
    main()
