"""Native monitor data tests; these never open a window or a camera."""
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from teleop_v2.desktop_preview import check_desktop_environment, format_joints, run_window, sample_monitor
from teleop_v2.io_workers import CameraFrameRef
from teleop_v2.runtime_api import PublicationBuffer


class TestDesktopPreview(unittest.TestCase):
    def test_uses_existing_camera_references_and_current_epoch(self):
        image=np.zeros((6,8,3),dtype=np.uint8);image.setflags(write=False)
        refs={name:CameraFrameRef(name,image,None,time.time(),time.monotonic(),1)
              for name in ("camera_0","camera_1")}
        hub=SimpleNamespace(snapshot_refs=lambda stale_s:refs)
        publication=PublicationBuffer()
        publication.offer_nowait(dict(epoch=2,record_monotonic=time.monotonic(),committed_q=[1.]*6))
        state=dict(state="PAUSED",epoch=3)
        sample=sample_monitor(hub,lambda:state,lambda:{"actual_q":[0.]*6},publication)
        self.assertEqual(set(sample["cameras"]),set(refs))
        self.assertIs(sample["cameras"]["camera_0"]["color"],image)
        self.assertNotIn("target_q",sample)
        state["epoch"]=2
        self.assertEqual(sample_monitor(hub,lambda:state,lambda:{},publication)["target_q"],[1.]*6)

    def test_camera_failure_produces_no_frozen_frame(self):
        def fail(stale_s):raise RuntimeError("Camera stale")
        sample=sample_monitor(SimpleNamespace(snapshot_refs=fail),lambda:{},lambda:{},None)
        self.assertEqual(sample["cameras"],{})
        self.assertEqual(sample["camera_error"],"Camera stale")

    def test_desktop_missing_display_is_actionable(self):
        with patch.dict(os.environ,{"DISPLAY":""}):
            with self.assertRaisesRegex(RuntimeError,"server desktop"):
                check_desktop_environment()

    def test_joint_labels_have_units_ready_for_window(self):
        self.assertIn("J1=+0.000",format_joints([0.]*6))
        self.assertEqual(format_joints(None),"waiting for feedback")

    def test_tk_startup_failure_is_visible_before_parent_is_woken(self):
        import queue
        import threading
        stopped=threading.Event()
        errors=queue.Queue(maxsize=1)
        observations=[]
        ready=SimpleNamespace(set=lambda:observations.append(stopped.is_set()))
        with patch("tkinter.Tk",side_effect=RuntimeError("display not accessible")):
            run_window(queue.Queue(),stopped,ready,errors,("camera_0",))
        self.assertEqual(observations,[True])
        self.assertIn("display not accessible",errors.get_nowait())

    def test_launcher_local_mode_has_no_web_server(self):
        root=Path(__file__).resolve().parents[1]
        env={**os.environ,"UR3_RELEASE_PYTHON":sys.executable,"UR3_VIEW":"local",
             "UR3_CAMERA_MODE":"single","UR3_CAMERA_0":"realsense:A","UR3_CAMERA_1":""}
        result=subprocess.run(["bash",str(root/"scripts/start-teleop-release.sh"),"check"],
                              env=env,capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn("--local-preview",result.stdout)
        self.assertNotIn("--api-port",result.stdout)


if __name__=="__main__":
    unittest.main()
