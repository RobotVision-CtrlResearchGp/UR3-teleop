#!/usr/bin/env python3
"""Install the native camera collection button without opening hardware."""
import argparse
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
MARKER = "X-UR3-60Hz-Launcher=true"


def install(directory: Path) -> Path:
    if not directory.is_dir():
        raise ValueError(f"Desktop directory not found: {directory}")
    target = directory / "UR3-60Hz测试.desktop"
    if target.exists() and MARKER not in target.read_text(encoding="utf-8"):
        raise FileExistsError(f"Refusing to overwrite unrelated launcher: {target}")
    def quoted(value):
        return '"' + str(value).replace('\\', '\\\\').replace('"', '\\"').replace('`', '\\`').replace('$', '\\$') + '"'
    entries = [(target, "UR3 四窗口控制台（30Hz）")]
    legacy = directory / "UR3本地相机.desktop"
    if legacy.exists():
        content = legacy.read_text(encoding="utf-8")
        if "X-UR3-Managed-Launcher=true" in content and str(ROOT) in content:
            entries.append((legacy, "UR3 本地相机（四窗口）"))
    for entry, name in entries:
        entry.write_text("\n".join([
            "[Desktop Entry]", "Version=1.0", "Type=Application", "Name=" + name,
            "Comment=一键打开遥操作输入、相机日志、双相机预览、回合审核；640×480@30fps，启动后暂停",
            "Exec=/usr/bin/gnome-terminal --window " + quoted("--title=UR3 遥操作输入") +
            " -- /bin/bash " + quoted(ROOT / "scripts/start-60hz-test.sh") + " hardware --preview-fps 30",
            "TryExec=/usr/bin/gnome-terminal", "Path=" + str(ROOT), "Icon=" + str(ROOT / "config/ur3-local-camera.svg"),
            "Terminal=false", "StartupNotify=false", "Categories=Science;Robotics;", MARKER,
            "X-UR3-Managed-Launcher=true", "",
        ]), encoding="utf-8")
        entry.chmod(0o755)
        if shutil.which("desktop-file-validate"):
            subprocess.run(["desktop-file-validate", str(entry)], check=True)
        if shutil.which("gio"):
            subprocess.run(["gio", "set", str(entry), "metadata::trusted", "true"], check=False)
        print(entry)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--desktop-dir", type=Path)
    args = parser.parse_args()
    install(args.desktop_dir or Path(subprocess.check_output(["xdg-user-dir", "DESKTOP"], text=True).strip()))
