"""Release regressions with fake devices only, including the actual localhost HTTP API."""

from __future__ import annotations

import io
import json
from pathlib import Path
import socket
import tarfile
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np

from teleop_v2.backends import FakeArmBackend
from teleop_v2.cameras import validate_camera_specs
from teleop_v2.config import CalibrationManifest, ControlConfig, MappingConfig, NOMINAL_DEMO_JOINTS_RAD
from teleop_v2.control_core import ControlState, TeleopControlCore, TouchInput
from teleop_v2.dataset import export_episode
from teleop_v2.io_workers import AsyncRecorder, CameraFrameRef, CameraHub
from teleop_v2.kinematics import UR3Kinematics
from teleop_v2.mailbox import LatestMailbox
from teleop_v2.runner import move_to_ready_pose
from teleop_v2.runtime_api import PublicationBuffer, RuntimeApi
from teleop_v2.transforms import PoseSE3


def camera_refs():
    refs = {}
    for i in range(2):
        color = np.full((4, 6, 3), 30 + i*60, dtype=np.uint8)
        depth = np.full((4, 6), 1000 + i*100, dtype=np.uint16)
        color.setflags(write=False); depth.setflags(write=False)
        name = f"camera_{i}"
        refs[name] = CameraFrameRef(name, color, depth, time.time() - .01*i, time.monotonic(), i+1)
    return refs


class Clock:
    mono = 100.
    wall = 1700000000.
    def advance(self, delta): self.mono += delta; self.wall += delta
    def sleep(self, delta): self.advance(delta)


class CoreFixture:
    def __init__(self, folder, capture_on_arm=True, recording=True):
        self.clock = Clock()
        c = self.clock
        self.arm = FakeArmBackend(NOMINAL_DEMO_JOINTS_RAD, follow_alpha=1., clock_monotonic=lambda:c.mono)
        self.arm_mb = LatestMailbox("arm", clock_monotonic=lambda:c.mono, clock_wall=lambda:c.wall)
        self.touch_mb = LatestMailbox("touch", clock_monotonic=lambda:c.mono, clock_wall=lambda:c.wall)
        self.recorder = AsyncRecorder(Path(folder)) if recording else None
        self.publication = PublicationBuffer()
        self.core = TeleopControlCore(control_config=ControlConfig(gripper_enabled=False, recording_enabled=recording),
            mapping_config=MappingConfig(), kinematics=UR3Kinematics(), arm_backend=self.arm,
            arm_mailbox=self.arm_mb, touch_mailbox=self.touch_mb, recorder=self.recorder,
            publication=self.publication, capture_on_arm=capture_on_arm,
            clock_monotonic=lambda:c.mono, clock_wall=lambda:c.wall, sleep_fn=c.sleep)
        self.seed()

    def seed(self):
        c = self.clock
        self.arm_mb.put(self.arm.read_feedback(), source_ts=c.wall, recv_monotonic=c.mono)
        pose = PoseSE3.from_position_rot((0.,0.,0.), np.eye(3), frame_id="/map")
        self.touch_mb.put(TouchInput(pose=pose), source_ts=c.wall, recv_monotonic=c.mono)

    def tick(self):
        self.clock.advance(.11)
        self.seed()
        self.core.ik_worker.step_once()
        return self.core.step_once(use_pacer=False)

    def close(self):
        self.core.request_pause("test_end")
        if self.recorder: self.recorder.close()


class TestReleaseCore(unittest.TestCase):
    def test_dual_identity_missing_duplicate_or_wrong_kind_rejected(self):
        self.assertEqual(validate_camera_specs(["realsense:A"],mode="single"),("realsense:A",))
        self.assertEqual(validate_camera_specs(["realsense:A"],mode="auto"),("realsense:A",))
        self.assertEqual(validate_camera_specs([" RealSense:A ","realsense:B"], require_dual_realsense=True),
                         ("realsense:A","realsense:B"))
        for specs in ([],["realsense:A"],["realsense:A","realsense:A"],
                      ["realsense:A","orbbec:B"],["realsense:","realsense:B"]):
            with self.subTest(specs=specs), self.assertRaises(ValueError):
                validate_camera_specs(specs, require_dual_realsense=True)
        with self.assertRaises(ValueError):
            CameraHub([SimpleNamespace(name="same"),SimpleNamespace(name="same")])

    def test_capture_toggle_does_not_arm_or_stop_motion_and_preview_continues(self):
        with tempfile.TemporaryDirectory() as folder:
            fixture = CoreFixture(folder, capture_on_arm=False)
            core = fixture.core
            try:
                with self.assertRaises(RuntimeError): core.set_capture_enabled(True)
                self.assertEqual(fixture.arm.send_count, 0)
                core.arm()
                self.assertTrue(fixture.tick().committed)
                self.assertEqual(core.recorded_frames, 0)
                self.assertIsNotNone(fixture.publication.latest())
                core.set_capture_enabled(True)
                self.assertTrue(fixture.tick().committed)
                self.assertEqual(core.recorded_frames, 1)
                core.set_capture_enabled(False)
                self.assertTrue(fixture.tick().committed)
                self.assertEqual(core.recorded_frames, 1)
                self.assertEqual(core.state, ControlState.ARMED)
                self.assertFalse(core.session_status()["capturing"])
                core.set_capture_enabled(True)
                fixture.tick()
                self.assertEqual(core.session_status()["capture_segment"], 2)
            finally: fixture.close()
            rows=[json.loads(line) for line in (Path(folder)/"episode_0/telemetry.jsonl").read_text().splitlines()]
            self.assertEqual([r["capture_segment"] for r in rows], [1,2])

    def test_preview_available_when_disk_recording_disabled(self):
        with tempfile.TemporaryDirectory() as folder:
            fixture = CoreFixture(folder, recording=False)
            try:
                fixture.core.arm()
                self.assertTrue(fixture.tick().committed)
                self.assertIsNotNone(fixture.publication.latest())
                with self.assertRaises(RuntimeError): fixture.core.set_capture_enabled(True)
            finally: fixture.close()

    def test_failed_ready_send_and_failed_stop_latch_main_core_without_retry(self):
        with tempfile.TemporaryDirectory() as folder:
            fixture = CoreFixture(folder, recording=False)
            core, clk = fixture.core, fixture.clock
            backend = SimpleNamespace(send_servo_j=lambda *a,**k:False, stop_servo=lambda:False)
            target = list(NOMINAL_DEMO_JOINTS_RAD); target[0] += .1
            with self.assertRaisesRegex(RuntimeError, "send_servo_j returned False"):
                move_to_ready_pose(arm_backend=backend, arm_mailbox=fixture.arm_mb,
                    kinematics=core.kinematics, target_q_rad=target,
                    clock_monotonic=lambda:clk.mono, sleep_fn=clk.sleep,
                    on_stop_failure=core.latch_external_arm_stop_failure)
            self.assertEqual(core.state, ControlState.FAULT)
            self.assertTrue(core.stop_unconfirmed)
            with self.assertRaises(RuntimeError): core.clear_fault("ordinary_clear")
            with self.assertRaises(RuntimeError): core.arm()
            self.assertEqual(fixture.arm.send_count, 0)

    def test_release_launcher_switches_single_dual_without_opening_devices(self):
        import os
        import subprocess
        import sys
        script=Path(__file__).resolve().parents[1]/"scripts/start-teleop-release.sh"
        env={**os.environ,"UR3_RELEASE_PYTHON":sys.executable,"UR3_CAMERA_0":"realsense:A",
             "UR3_CAMERA_1":"","UR3_CAMERA_MODE":"auto"}
        result=subprocess.run(["bash",str(script),"check"],env=env,capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.count("--camera "),1)
        env.update(UR3_CAMERA_1="realsense:B",UR3_CAMERA_MODE="dual")
        result=subprocess.run(["bash",str(script),"check"],env=env,capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.count("--camera "),2)
        env["UR3_CAMERA_MODE"]="single"
        result=subprocess.run(["bash",str(script),"check"],env=env,capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(result.stdout.count("--camera "),1)
        env.update(UR3_CAMERA_1="",UR3_CAMERA_MODE="dual")
        result=subprocess.run(["bash",str(script),"check"],env=env,capture_output=True,text=True,timeout=10)
        self.assertNotEqual(result.returncode,0)

    def test_ready_abort_also_latches_raising_stop(self):
        with tempfile.TemporaryDirectory() as folder:
            fixture = CoreFixture(folder, recording=False)
            core, clk = fixture.core, fixture.clock
            calls=[]
            def stop(): calls.append("stop"); raise ConnectionError("unknown outcome")
            backend=SimpleNamespace(send_servo_j=lambda *a,**k:True, stop_servo=stop)
            target=list(NOMINAL_DEMO_JOINTS_RAD);target[0]+=.1
            def abort(): return "operator" if calls else None
            def send(*a,**k): calls.append("send"); return True
            backend.send_servo_j=send
            with self.assertRaisesRegex(RuntimeError,"stop_servo raised"):
                move_to_ready_pose(arm_backend=backend, arm_mailbox=fixture.arm_mb,
                    kinematics=core.kinematics, target_q_rad=target, abort_check=abort,
                    clock_monotonic=lambda:clk.mono, sleep_fn=clk.sleep,
                    on_stop_failure=core.latch_external_arm_stop_failure)
            self.assertEqual(calls,["send","stop"])
            self.assertTrue(core.stop_unconfirmed)

    def test_relative_calibration_urdf_resolves_against_manifest(self):
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/"manifest.json"
            p.write_text(json.dumps({"urdf_path":"robot.urdf"}))
            manifest=CalibrationManifest.from_json_file(p)
            self.assertEqual(manifest.urdf_path,str(Path(folder)/"robot.urdf"))


class TestPublication(unittest.TestCase):
    def make_api(self, folder):
        status=dict(state="ARMED",epoch=3)
        buffer=PublicationBuffer()
        buffer.offer_nowait(dict(epoch=3,record_monotonic=time.monotonic(),actual_q=[0.]*6,camera_refs=camera_refs()))
        return RuntimeApi(publication=buffer,status=lambda:dict(status),token_file=Path(folder)/"api-token",
                          port=0,run_id="fake-test"),status

    def test_nonblocking_buffer_skips_only_preview(self):
        buffer=PublicationBuffer()
        buffer.offer_nowait({"frame":1})
        with buffer._lock:
            buffer.offer_nowait({"frame":2})
        self.assertEqual(buffer.latest()["frame"],1)
        self.assertEqual(buffer.skipped,1)

    def test_bounded_samples_stale_flag_and_epoch_excludes_previous_targets(self):
        with tempfile.TemporaryDirectory() as folder:
            api,status=self.make_api(folder)
            api.sample_once();first=api.snapshot()[0]["sample"]
            self.assertTrue(api.snapshot()[0]["telemetry_fresh"])
            packet=api.publication.latest()
            api.publication.offer_nowait({**packet,"record_monotonic":time.monotonic()-1.})
            api.sample_once()
            self.assertFalse(api.snapshot()[0]["telemetry_fresh"])
            status["epoch"]=4
            api.sample_once()
            self.assertIsNone(api.snapshot()[0]["telemetry"])
            for _ in range(9):api.sample_once()
            with self.assertRaises(LookupError):api.snapshot(first)
            self.assertEqual(len(api._samples),8)

    def test_queued_commands_reject_motion_replay_expired_and_old_epoch(self):
        with tempfile.TemporaryDirectory() as folder:
            api,_=self.make_api(folder)
            changes=[]
            core=SimpleNamespace(epoch=3,set_capture_enabled=lambda x:changes.append(x),request_pause=lambda x:changes.append(x))
            def submit(action,key,epoch=3):return api.submit(dict(session_id=api.session_id,action=action,epoch=epoch,request_id=key))
            for action in ["arm","ready","clear_fault","gripper_close"]:
                with self.assertRaises(ValueError):submit(action,action)
            submit("capture_start","one")
            submit("capture_start","one")
            self.assertEqual(api.commands.qsize(),1)
            api.process_commands(core)
            self.assertEqual(changes,[True])
            submit("capture_start","old",epoch=2)
            api.process_commands(core)
            self.assertEqual(api._results["old"]["state"],"rejected")
            submit("capture_stop","expired")
            with patch("teleop_v2.runtime_api.time.monotonic",return_value=time.monotonic()+2.):
                api.process_commands(core)
            self.assertEqual(api._results["expired"]["state"],"rejected")
            submit("pause","pause")
            self.assertTrue(api.process_commands(core,ready_move=True))
            self.assertEqual(changes[-1],"api_operator_pause")

    def test_real_http_dual_frames_tokens_and_sse_without_hardware(self):
        with tempfile.TemporaryDirectory() as folder:
            api,_=self.make_api(folder)
            api.start()
            try:
                root=f"http://127.0.0.1:{api.port}"
                def get(path,auth=True):
                    headers={"Authorization":"Bearer "+api.token} if auth else {}
                    return urlopen(Request(root+path,headers=headers),timeout=2.)
                with self.assertRaises(HTTPError) as denied:get("/v1/status",False)
                self.assertEqual(denied.exception.code,401)
                with get("/v1/snapshot") as response:doc=json.load(response)
                self.assertEqual(set(doc["cameras"]),{"camera_0","camera_1"})
                for name,meta in doc["cameras"].items():
                    with get(meta["color_url"]) as response: self.assertEqual(response.read(2),b'\xff\xd8')
                    with get(meta["depth_url"]) as response:depth=np.load(io.BytesIO(response.read()),allow_pickle=False)
                    np.testing.assert_array_equal(depth,api.snapshot(doc["sample"])[1][name].depth)
                with get("/v1/events") as response:
                    self.assertEqual(response.readline(),b'event: snapshot\n')
                    self.assertTrue(response.readline().startswith(b'data: '))
                body=json.dumps(dict(session_id=api.session_id,epoch=3,action="capture_stop")).encode()
                with urlopen(Request(root+"/v1/commands",data=body,headers={"Authorization":"Bearer "+api.token}),timeout=2.) as response:
                    self.assertEqual(response.status,202)
                self.assertEqual(api.commands.qsize(),1)
                self.assertEqual(api.token_file.stat().st_mode & 0o777,0o600)
            finally:api.close()
            self.assertFalse(api.token_file.exists())


class TestDatasetExport(unittest.TestCase):
    def create_episode(self, folder):
        root=Path(folder)
        rec=AsyncRecorder(root)
        rec.start_episode({"extra":{"cameras":[{"serial":"A"},{"serial":"B"}]}})
        for frame in range(2):
            rec.enqueue_nowait(dict(episode=0,frame=frame,record_unix=time.time()+frame,
                actual_q=[0.]*6,actual_qd=[0.]*6,committed_q=[0.]*6,camera_refs=camera_refs()))
        rec.close()
        (root/"summary.json").write_text(json.dumps({"final_state":"PAUSED"}))
        return root/"episode_0"

    def test_dual_bundle_keeps_telemetry_images_and_hashes_together(self):
        import hashlib
        with tempfile.TemporaryDirectory() as folder:
            episode=self.create_episode(folder)
            output=Path(folder)/"export.tar.gz"
            report=export_episode(episode,output)
            self.assertEqual(report["records"],2)
            with tarfile.open(output) as archive:
                manifest=json.load(archive.extractfile("dataset-manifest.json"))
                self.assertEqual(manifest["camera_names"],["camera_0","camera_1"])
                for name,digest in manifest["sha256"].items():
                    self.assertEqual(hashlib.sha256(archive.extractfile(name).read()).hexdigest(),digest)
                rows=[json.loads(x) for x in archive.extractfile("telemetry.jsonl").read().splitlines()]
                self.assertEqual(rows[0]["camera_sync"]["camera_count"],2)
            with self.assertRaises(FileExistsError):export_episode(episode,output)

    def test_export_rejects_live_missing_image_and_path_traversal(self):
        with tempfile.TemporaryDirectory() as folder:
            episode=self.create_episode(folder)
            summary=Path(folder)/"summary.json"
            saved=summary.read_text();summary.unlink()
            with self.assertRaisesRegex(ValueError,"closed"):export_episode(episode,Path(folder)/"no.tar.gz")
            summary.write_text(saved)
            telemetry=episode/"telemetry.jsonl"
            original=telemetry.read_text()
            rows=[json.loads(line) for line in original.splitlines()]
            rows[0]["cameras"]["camera_0"]["color_file"]="../../outside.npy"
            telemetry.write_text("\n".join(json.dumps(r) for r in rows))
            with self.assertRaisesRegex(ValueError,"escapes"):export_episode(episode,Path(folder)/"no.tar.gz")
            telemetry.write_text(original)
            (episode/"cameras/camera_1/000000_depth.npy").unlink()
            with self.assertRaises(OSError):export_episode(episode,Path(folder)/"no.tar.gz")
            self.assertFalse((Path(folder)/"no.tar.gz").exists())

    def test_single_view_export_accepted_and_explicit_dual_can_reject(self):
        with tempfile.TemporaryDirectory() as folder:
            episode=self.create_episode(folder)
            path=episode/"telemetry.jsonl"
            rows=[json.loads(line) for line in path.read_text().splitlines()]
            for row in rows:del row["cameras"]["camera_1"]
            path.write_text("\n".join(json.dumps(row) for row in rows))
            report=export_episode(episode,Path(folder)/"single.tar.gz")
            self.assertEqual(report["cameras"],["camera_0"])
            with self.assertRaisesRegex(ValueError,"two cameras"):
                export_episode(episode,Path(folder)/"dual.tar.gz",require_dual=True)


if __name__ == "__main__":
    unittest.main()
