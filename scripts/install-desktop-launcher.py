#!/usr/bin/env python3
"""Install this project's native-preview launcher. Never starts devices or the launcher."""
import argparse
from pathlib import Path
import shutil
import subprocess

ROOT=Path(__file__).resolve().parents[1]
MARKER="X-UR3-Managed-Launcher=true"


def install(desktop):
    desktop=Path(desktop)
    if not desktop.is_dir():
        raise ValueError(f"Desktop directory not found: {desktop}")
    target=desktop/"UR3本地相机.desktop"
    if target.exists() and MARKER not in target.read_text():
        raise FileExistsError(f"Refusing to overwrite an existing unrelated launcher: {target}")
    def quoted(value):
        return '"'+str(value).replace('\\','\\\\').replace('"','\\"').replace('`','\\`').replace('$','\\$')+'"'
    target.write_text("\n".join([
        "[Desktop Entry]","Version=1.0","Type=Application","Name=UR3 本地相机与采集",
        "Comment=先填写参数，留空用默认值；启动本地预览并保持PAUSED",
        "Exec=/bin/bash "+quoted(ROOT/"scripts/desktop-local-camera.sh"),
        "TryExec=/bin/bash","Path="+str(ROOT),"Icon="+str(ROOT/"config/ur3-local-camera.svg"),
        "Terminal=true","StartupNotify=false","Categories=Science;Robotics;",MARKER,"",
    ]),encoding="utf-8")
    target.chmod(0o755)
    if shutil.which("desktop-file-validate"):
        subprocess.run(["desktop-file-validate",str(target)],check=True)
    trusted=False
    if shutil.which("gio"):
        result=subprocess.run(["gio","set",str(target),"metadata::trusted","true"],
                              capture_output=True,text=True,timeout=10)
        trusted=result.returncode==0
        if not trusted:print("Desktop trust metadata unavailable; use right-click → Allow Launching if prompted.")
    print(f"Installed: {target}\nExecutable: yes\nTrusted metadata: {trusted}\nDevices started: no")
    return target


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--desktop-dir",type=Path,default=None)
    args=parser.parse_args()
    directory=args.desktop_dir or Path(subprocess.check_output(["xdg-user-dir","DESKTOP"],text=True).strip())
    install(directory)
