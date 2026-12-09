#!/usr/bin/env python3
"""Build and validate a local release from an explicit source allowlist. No git/network/devices."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
from importlib.metadata import PackageNotFoundError, version
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile

ROOT=Path(__file__).resolve().parents[1]


def build(destination: Path, include_site_config: bool=False) -> dict:
    # Lazy import requires the same environment used by the runtime/tests.
    sys.path.insert(0,str(ROOT))
    from teleop_v2 import __version__
    fixed=["teleop_v2.py","TELEOP_V2.md","TELEOP_V2_OPERATIONS.md","RELEASE_NOTES.md",
        "BACKEND_API.md","RELEASE_GUIDE.md","requirements-release.txt",
        "real/camera_adapters.py","real/robotiq_modbus.py","real/ur3_feedback.py","sim/mapping.py",
        "config/teleop-release.env.example","scripts/start-teleop-release.sh",
        "scripts/verify-teleop-release.py","scripts/build-teleop-release.py","scripts/export-teleop-session.py",
        "scripts/check-local-preview.py","scripts/check-parameter-form.py",
        "scripts/desktop-local-camera.sh","scripts/install-desktop-launcher.py",
        "scripts/configure-desktop-teleop.py","scripts/teleop-launch-defaults.py",
        "config/ur3-local-camera.svg"]
    files=[ROOT/name for name in fixed]
    for pattern in ("teleop_v2/*.py","teleop_v2/assets/*"):
        files.extend(p for p in ROOT.glob(pattern) if p.is_file())
    # Collector-dependent tests stay repo-only; the 30Hz collection chain is not packaged.
    collector_tests={"test_60hz_launcher.py","test_camera_collection_split.py","test_camera_episode_review.py"}
    files.extend(p for p in ROOT.glob("tests_v2/*.py") if p.is_file() and p.name not in collector_tests)
    if include_site_config:
        files.append(ROOT/"config/teleop_v2_calibration.json")
        files.extend(ROOT/name for name in ("config/desktop-cameras.env","config/jj-ur3.env") if (ROOT/name).is_file())
    before={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    destination=Path(destination)
    destination.mkdir(parents=True,exist_ok=True)
    stamp=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    name=f"ur3-teleop-{__version__}-{stamp}"
    output=destination/(name+".tar.gz")
    with tempfile.TemporaryDirectory(prefix="ur3-release-") as folder:
        tmp=Path(folder);stage=tmp/name;stage.mkdir()
        for source in files:
            target=stage/source.relative_to(ROOT)
            target.parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(source,target)
        if include_site_config:
            cal=stage/"config/teleop_v2_calibration.json"
            raw=json.loads(cal.read_text())
            model=Path(raw["urdf_path"])
            if not model.is_absolute(): model=(ROOT/"config"/model).resolve()
            if hashlib.sha256(model.read_bytes()).hexdigest()!=raw["urdf_sha256"]:
                raise ValueError("Site calibration URDF hash mismatch; refusing to package")
            shutil.copy2(model,stage/"config/ur3_cb3_calibrated.urdf")
            raw["urdf_path"]="ur3_cb3_calibrated.urdf"
            cal.write_text(json.dumps(raw,indent=2)+"\n")
        env={**os.environ,"PYTHONDONTWRITEBYTECODE":"1","PYTHONPATH":str(stage)}
        validation=stage/"validation";validation.mkdir()
        commands=[
            [sys.executable,"-m","unittest","discover","-s","tests_v2"],
            [sys.executable,"teleop_v2.py","--version"],
            [sys.executable,"teleop_v2.py","--mode","offline","--duration-s","1",
             "--output-root",str(tmp/"offline-evidence")],
        ]
        results=[]
        for index,command in enumerate(commands):
            result=subprocess.run(command,cwd=stage,env=env,stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT,text=True,timeout=120)
            (validation/f"check-{index}.log").write_text(result.stdout)
            results.append(dict(argv=command,returncode=result.returncode))
            print(result.stdout,flush=True)
            if result.returncode:
                # Keep failed evidence without producing a release archive.
                failed=destination/(name+"-failed-validation")
                shutil.copytree(validation,failed)
                raise RuntimeError(f"Release validation failed; evidence: {failed}")
        for summary in (tmp/"offline-evidence").glob("*/summary.json"):
            shutil.copy2(summary,validation/"offline-summary.json")
        if include_site_config:
            from teleop_v2.config import CalibrationManifest
            manifest=CalibrationManifest.from_json_file(stage/"config/teleop_v2_calibration.json")
            if not manifest.is_hardware_ready:
                raise RuntimeError(f"Packaged site calibration failed: {manifest.hardware_blockers()}")
        after={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
        if before!=after:
            raise RuntimeError("Source files changed during validation; rebuild the new snapshot")
        dependencies={}
        for dependency in ("numpy","ruckig","ur_rtde","Pillow","minimalmodbus","pyserial","pyrealsense2"):
            try:dependencies[dependency]=version(dependency)
            except PackageNotFoundError:dependencies[dependency]="not installed; hardware unavailable"
        hashes={str(p.relative_to(stage)):hashlib.sha256(p.read_bytes()).hexdigest()
                for p in sorted(stage.rglob("*")) if p.is_file()}
        report=dict(version=__version__,created_utc=stamp,site_config_included=include_site_config,
            verification="Offline tests incl. localhost API with fake cameras + offline self-test; no physical test",
            validation_commands=results,dependencies=dependencies,source_sha256=before,sha256=hashes,
            frontend_included=True,browser_frontend_included=False,parameter_form_included=True,
            desktop_preview_included=True,dual_physical_cameras_verified=False)
        (stage/"RELEASE.json").write_text(json.dumps(report,indent=2)+"\n")
        # Validate checksums before archive creation using the delivered verifier.
        subprocess.run([sys.executable,str(stage/"scripts/verify-teleop-release.py"),str(stage)],
                       cwd=stage,env=env,check=True,timeout=15)
        with output.open("xb") as stream:
            try:
                with tarfile.open(fileobj=stream,mode="w:gz") as archive:
                    archive.add(stage,arcname=name)
            except BaseException:
                output.unlink(missing_ok=True)
                raise
    digest=hashlib.sha256(output.read_bytes()).hexdigest()
    checksum=output.with_suffix(output.suffix+".sha256")
    checksum.write_text(f"{digest}  {output.name}\n")
    result=dict(version=__version__,archive=str(output.resolve()),sha256=digest,files=len(hashes)+1)
    print(json.dumps(result,indent=2),flush=True)
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir",type=Path,default=ROOT/".runtime/releases")
    parser.add_argument("--include-site-config",action="store_true",
                        help="Include this cell's calibration and URDF; reuse only with the same hardware")
    args=parser.parse_args()
    build(args.output_dir,args.include_site_config)
