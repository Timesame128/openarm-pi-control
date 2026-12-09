"""PICO preview and task selector for the Ubuntu desktop."""
import os
from pathlib import Path
import subprocess
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import yaml

ROOT = Path(__file__).resolve().parents[3] / "teaching"
DEFAULT_CONFIG = ROOT / "configs/left-safe-native.yaml"
empty = yaml.safe_load(DEFAULT_CONFIG.read_text(encoding="utf-8"))["vr_empty_defaults"]
window = tk.Tk()
window.title("OpenArm  ·  PICO VR")
box = ttk.Frame(window, padding=20)
box.grid()
ttk.Label(box, text="左手柄 → 左臂　　右手柄 → 右臂（仅预览）", font=("Sans", 16)).grid(row=0,column=0,columnspan=3,sticky="w")
name = tk.StringVar(value=os.environ.get("OPENARM_VR_DATASET", empty["dataset"]))
task = tk.StringVar(value=os.environ.get("OPENARM_VR_PROMPT", empty["prompt"] if name.get() == empty["dataset"] else ""))
source = tk.StringVar(value="pico")
inputs = ttk.Frame(box)
inputs.grid(row=1, column=0, columnspan=3, sticky="w", pady=8)
ttk.Radiobutton(inputs, text="官方 PICO APK · 无线", variable=source, value="pico").pack(side="left")
ttk.Radiobutton(inputs, text="WebXR 浏览器", variable=source, value="webxr").pack(side="left", padx=18)
config = tk.StringVar(value=os.environ.get("OPENARM_LEFT_CONFIG", str(DEFAULT_CONFIG)))
for row, (label, variable) in enumerate([("数据集",name),("新任务指令",task),("现场配置",config)],2):
    ttk.Label(box,text=label).grid(row=row,column=0,padx=5,pady=7,sticky="w")
    field = ttk.Entry(box, textvariable=variable, width=48)
    field.grid(row=row,column=1,sticky="ew")


def choose():
    path = filedialog.askopenfilename(filetypes=[("现场配置","*.yaml *.yml")])
    if path:
        config.set(path)


def launch(live):
    cmd = [str(ROOT / "vr.sh"), "--input", source.get(), "--hand", "left" if live else "both"]
    env = os.environ.copy()
    env.pop("OPENARM_VR_EMPTY_CONFIRMED", None)
    if live:
        cmd.extend(["--dataset",name.get()])
        if task.get().strip():
            cmd.extend(["--task",task.get()])
        env["OPENARM_LEFT_CONFIG"] = config.get()
        check = subprocess.run(cmd + ["--check"], capture_output=True, text=True, env=env)
        if check.returncode:
            messagebox.showerror("任务配置",check.stderr or check.stdout)
            return
        use_empty = (Path(config.get()).resolve() == DEFAULT_CONFIG.resolve()
                     and name.get() == empty["dataset"] and task.get().strip() == empty["prompt"])
        details = (f"\n承托方案\n{empty['support']}\n\n故障及停用交接\n{empty['handoff']}\n"
                   if use_empty else "")
        if not messagebox.askokcancel("本次现场授权",
                check.stdout + details + "\n已核实上述方案覆盖本次负载、行程和停用交接，确认并授权本次会话？\n打开后仍需在现场窗口单独使能。",
                default=messagebox.CANCEL, parent=window):
            return
        if use_empty:
            env["OPENARM_VR_EMPTY_CONFIRMED"] = yaml.safe_dump(empty, allow_unicode=True)
        env["OPENARM_LEFT_HARDWARE_AUTHORIZED"] = "1"
        # Keep the form available until the same checks used by --live pass.
        field = subprocess.run(cmd + ["--check-field"], capture_output=True, text=True, env=env)
        if field.returncode:
            reason = field.stderr.strip() or field.stdout.strip() or f"检查进程退出码 {field.returncode}"
            messagebox.showerror("现场示教未启动",
                f"{reason}\n\n现场配置文件\n{config.get()}\n\n请核对现场配置，或返回使用「双手预览」。",
                parent=window)
            return
        cmd.append("--live")
    else:
        env.pop("OPENARM_LEFT_HARDWARE_AUTHORIZED", None)
        cmd.append("--preview")
    window.destroy()
    os.execve(cmd[0],cmd,env)


ttk.Button(box,text="选择",command=choose).grid(row=4,column=2,padx=4)
ttk.Label(box,text="无线模式先启动 Windows 转发，在 APK 里填写转发窗口显示的电脑 IP。\n"
                   "浏览器模式使用 http://127.0.0.1:8765。续录时任务指令可留空。").grid(
    row=5,column=0,columnspan=3,pady=12,sticky="w")
ttk.Button(box,text="双手预览",command=lambda:launch(False)).grid(row=6,column=0,pady=8)
ttk.Button(box,text="左手柄 → 左臂 · 现场示教",command=lambda:launch(True)).grid(row=6,column=1,pady=8,sticky="e")
window.mainloop()
