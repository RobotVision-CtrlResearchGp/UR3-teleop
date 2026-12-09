"""Native pre-launch parameter form. This module never connects to hardware."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import shlex
import subprocess
from typing import Any

from .cameras import validate_camera_specs
from .launch_parameters import PARAMETERS, ParameterError, parameter_arguments, resolve_parameters


CAMERA_LABELS = {
    "dual": "双视角：场景 + 腕部",
    "single": "单视角：场景相机",
    "auto": "自动：按已配置的相机",
}


@dataclass(frozen=True)
class LaunchSelection:
    values: dict[str, float | int]
    camera_mode: str


def launch_plan(selection: LaunchSelection, root: Path) -> tuple[list[str], dict[str, str]]:
    """Whitelisted numeric argv only. No eval, shell text construction or motion command."""
    if selection.camera_mode not in CAMERA_LABELS:
        raise ValueError("Unsupported camera mode")
    arguments = parameter_arguments(selection.values)
    env = dict(os.environ, UR3_VIEW="local", UR3_CAMERA_MODE=selection.camera_mode)
    cameras = [env.get("UR3_CAMERA_0", "")]
    if selection.camera_mode != "single" and env.get("UR3_CAMERA_1"):
        cameras.append(env["UR3_CAMERA_1"])
    validate_camera_specs(cameras, mode=selection.camera_mode)
    return ["bash", str(root/"scripts/start-teleop-release.sh"), "hardware", *arguments], env


def start_selection(selection: LaunchSelection, root: Path) -> int:
    command, env = launch_plan(selection, root)
    values = resolve_parameters(selection.values)
    print(f"本次参数：持续 {values['duration_s']:g} 秒；夹爪力度 {values['gripper_force']}；"
          f"夹爪速度 {values['gripper_speed']}；相机模式 {selection.camera_mode}", flush=True)
    print("已确认参数，即将初始化设备；保持 PAUSED，运动仍需终端 r 回车。", flush=True)
    print("执行：" + shlex.join(command), flush=True)
    # Inherit the operator terminal so r/s/q and the hardware TTY gate still work.
    return subprocess.run(command, cwd=root, env=env, check=False).returncode


class ParameterForm:
    def __init__(self, root: Any, *, camera_mode: str, scene_camera: str, wrist_camera: str):
        import tkinter as tk
        from tkinter import ttk
        from tkinter import font

        if camera_mode not in CAMERA_LABELS:
            raise ValueError("Camera mode must be auto, single or dual")
        self.root = root
        self.scene_camera, self.wrist_camera = scene_camera, wrist_camera
        self.initial_mode = camera_mode
        self.result: LaunchSelection | None = None
        root.title("UR3 启动参数 — 留空使用默认值")
        height = max(600, min(760, root.winfo_screenheight()-70))
        root.geometry(f"980x{height}")
        root.minsize(880, 600)
        root.configure(bg="#f3f6fb")
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont"):
            font.nametofont(name).configure(family="Noto Sans CJK SC", size=10)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("TFrame", background="#f3f6fb")
        style.configure("TLabel", background="#f3f6fb", foreground="#172339")
        style.configure("Muted.TLabel", foreground="#52647a")
        style.configure("Title.TLabel", font=("Noto Sans CJK SC", 20, "bold"))
        style.configure("Field.TLabel", font=("Noto Sans CJK SC", 11, "bold"))
        style.configure("Default.TLabel", foreground="#2563a7")
        style.configure("TEntry", padding=6)
        style.configure("Invalid.TEntry", bordercolor="#c72d38", lightcolor="#c72d38")
        style.configure("TButton", padding=(13, 8))
        style.configure("Start.TButton", background="#185cc7", foreground="white", font=("Noto Sans CJK SC",11,"bold"))
        style.map("Start.TButton", background=[("active", "#154b9d")])
        style.configure("TNotebook", background="#f3f6fb", borderwidth=0)
        style.configure("TNotebook.Tab", padding=(20, 9))

        outer = ttk.Frame(root, padding=(24, 18, 24, 14))
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="设置本次采集参数", style="Title.TLabel").pack(anchor="w")
        ttk.Label(outer, text="每项都可留空，自动使用右侧默认值。只影响本次启动，不覆盖原文件。",
                  style="Muted.TLabel").pack(anchor="w", pady=(3, 12))
        device = ttk.Frame(outer)
        device.pack(fill="x", pady=(0, 5))
        ttk.Label(device, text="相机视角", style="Field.TLabel").pack(side="left", padx=(0, 12))
        self.camera_var = tk.StringVar(root, CAMERA_LABELS[camera_mode])
        self.camera_choice = ttk.Combobox(device, state="readonly", width=31,
            values=list(CAMERA_LABELS.values()), textvariable=self.camera_var)
        self.camera_choice.pack(side="left")
        ttk.Label(device, text="切换视角将在点击启动后生效", style="Muted.TLabel").pack(side="left", padx=14)
        identities = f"场景：{scene_camera or '未配置'}    |    腕部：{wrist_camera or '未配置'}"
        ttk.Label(outer, text=identities, style="Muted.TLabel", wraplength=900).pack(anchor="w", pady=(1, 12))

        self.notebook = ttk.Notebook(outer)
        self.notebook.pack(fill="both", expand=True)
        self.variables, self.entries, self.page_canvases = {}, {}, {}
        for group in dict.fromkeys(parameter.group for parameter in PARAMETERS):
            page = ttk.Frame(self.notebook, padding=(20, 14))
            self.notebook.add(page, text=group)
            canvas = tk.Canvas(page, bg="#f3f6fb", highlightthickness=0)
            scrollbar = ttk.Scrollbar(page, orient="vertical", command=canvas.yview)
            scrollbar.pack(side="right", fill="y")
            canvas.pack(side="left", fill="both", expand=True)
            canvas.configure(yscrollcommand=scrollbar.set)
            body = ttk.Frame(canvas)
            window = canvas.create_window((0, 0), window=body, anchor="nw")
            canvas.bind("<Configure>", lambda event,c=canvas,w=window:c.itemconfigure(w,width=event.width))
            body.bind("<Configure>", lambda event,c=canvas:c.configure(scrollregion=c.bbox("all")))
            self.page_canvases[group] = canvas
            for parameter in (p for p in PARAMETERS if p.group == group):
                row = ttk.Frame(body)
                row.pack(fill="x", pady=(0, 14))
                row.columnconfigure(0, weight=1, minsize=220)
                row.columnconfigure(1, minsize=150)
                row.columnconfigure(2, weight=1, minsize=260)
                ttk.Label(row, text=parameter.title, style="Field.TLabel").grid(row=0, column=0, sticky="w")
                variable = tk.StringVar(root, "")
                entry = ttk.Entry(row, textvariable=variable, width=15)
                entry.grid(row=0, column=1, sticky="w", padx=(8, 18))
                default = f"留空 → 默认 {parameter.text(parameter.default)} {parameter.unit}"
                ttk.Label(row, text=default, style="Default.TLabel").grid(row=0, column=2, sticky="w")
                ttk.Label(row, text=parameter.description, style="Muted.TLabel", wraplength=760,
                          justify="left").grid(row=1, column=0, columnspan=3, sticky="w", pady=(5, 0))
                self.variables[parameter.name] = variable
                self.entries[parameter.name] = entry

        self.message = tk.StringVar(root, "全部留空即可沿用当前默认参数。高级控制参数可保持不填。")
        self.message_label = ttk.Label(outer, textvariable=self.message, wraplength=900,
                                       foreground="#3b5b7b", justify="left")
        self.message_label.pack(fill="x", pady=(12, 8))
        actions = ttk.Frame(outer)
        actions.pack(fill="x")
        ttk.Button(actions, text="取消", command=self.cancel).pack(side="left")
        ttk.Button(actions, text="清空输入，用默认值", command=self.reset).pack(side="left", padx=8)
        ttk.Button(actions, text="仅检查参数", command=lambda:self.submit(start=False)).pack(side="left")
        ttk.Button(actions, text="应用参数并启动（PAUSED）", style="Start.TButton",
                   command=lambda:self.submit(start=True)).pack(side="right")
        ttk.Label(outer, text="启动按钮只初始化设备与预览；机械臂运动仍需终端 r 回车。关闭此窗口会取消启动。",
                  style="Muted.TLabel", wraplength=900).pack(anchor="w", pady=(10, 0))
        root.protocol("WM_DELETE_WINDOW", self.cancel)
        root.bind("<Escape>", lambda event:self.cancel())

    def reset(self) -> None:
        for name, variable in self.variables.items():
            variable.set("")
            self.entries[name].configure(style="TEntry")
        self.camera_var.set(CAMERA_LABELS[self.initial_mode])
        self.message_label.configure(foreground="#3b5b7b")
        self.message.set("已清空输入：本次将使用每项右侧显示的默认值。")

    def submit(self, *, start: bool) -> LaunchSelection | None:
        for entry in self.entries.values():
            entry.configure(style="TEntry")
        try:
            values = resolve_parameters({name:variable.get() for name,variable in self.variables.items()})
            mode = next(key for key,label in CAMERA_LABELS.items() if label == self.camera_var.get())
            specs = [self.scene_camera]
            if mode != "single" and self.wrist_camera:
                specs.append(self.wrist_camera)
            validate_camera_specs(specs, mode=mode)
        except ParameterError as exc:
            for name in exc.errors:
                self.entries[name].configure(style="Invalid.TEntry")
            first = next(iter(exc.errors))
            self.entries[first].focus_set()
            # Bring a hidden advanced/mapping field into view when it is invalid.
            parameter = next(p for p in PARAMETERS if p.name == first)
            groups = list(dict.fromkeys(p.group for p in PARAMETERS))
            self.notebook.select(groups.index(parameter.group))
            self.root.update_idletasks()
            canvas = self.page_canvases[parameter.group]
            content = self.entries[first].master.master
            canvas.yview_moveto(self.entries[first].master.winfo_y()/max(1,content.winfo_height()))
            self.message_label.configure(foreground="#b42332")
            self.message.set(next(iter(exc.errors.values())))
            return None
        except (ValueError, StopIteration) as exc:
            self.message_label.configure(foreground="#b42332")
            self.message.set("相机配置不完整，请选择单视角或确认两台相机序列号：" + str(exc))
            return None
        selection = LaunchSelection(values, mode)
        self.message_label.configure(foreground="#167044")
        self.message.set(f"检查通过：每轮 {values['duration_s']:g} 秒；夹爪力度 {values['gripper_force']}；"
                         f"夹爪速度 {values['gripper_speed']}；{CAMERA_LABELS[mode]}。尚未打开设备。")
        if start:
            self.result = selection
            self.root.destroy()
        return selection

    def cancel(self) -> None:
        self.result = None
        self.root.destroy()


def show_parameter_form(*, camera_mode: str, scene_camera: str, wrist_camera: str) -> LaunchSelection | None:
    import tkinter as tk

    root = tk.Tk()
    form = ParameterForm(root, camera_mode=camera_mode, scene_camera=scene_camera, wrist_camera=wrist_camera)
    root.mainloop()
    return form.result
