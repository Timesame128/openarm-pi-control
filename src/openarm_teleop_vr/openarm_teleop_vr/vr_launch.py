"""Start the isolated headset preview, validate a dataset, or launch the VR graph."""
import argparse
from ipaddress import IPv4Address
import os
from pathlib import Path
import time

import numpy as np
import yaml

from recording_tasks import recording_tasks
from openarm_teleop_vr.openarm_teleop_vr.vr_pose import Clutch

ROOT = Path(__file__).resolve().parents[3] / "teaching"


class PreviewArm:
    """Virtual TCP and normalized opening for one side, independent of hardware calibration."""

    def __init__(self, side):
        self.clutch = Clutch((0., 1.), side=side)
        self.pose = np.array([0., 0., 0., 1., 0., 0., 0.])
        self.opening = 1.

    def update(self, sample, now_ns):
        target = self.clutch.update(sample, now_ns, self.pose, self.opening)
        if target is not None:
            self.pose, self.opening = target[:7], target[7]
            state = "跟随"
        elif sample is None:
            state = "等待追踪"
        else:
            state = "请先松开侧握键" if sample.grip else "保持"
        xyz = " ".join(f"{n:+.0f}" for n in self.pose[:3] * 1000)
        return f"{state}    XYZ  {xyz} mm    夹爪开度 {self.opening:.0%}"


def preview(hand):
    from openarm_teleop_vr.openarm_teleop_bridge_vr.vr_link import make_link
    link = make_link(hand, preview=True)
    arms = {side: PreviewArm(side) for side in link.sides}
    labels = {"left": "左手柄 → 左臂", "right": "右手柄 → 右臂"}
    print(f"仅预览，未启动 Dora、相机或电机。{link.instructions}，Ctrl+C 退出。", flush=True)
    server = link.start()
    last_speed = None
    try:
        while not server.should_exit:
            samples = {side: link.read(side) for side in arms}
            now = time.monotonic_ns()
            lines = {side: arm.update(samples.get(side), now) for side, arm in arms.items()}
            if lines != link.preview_lines or link.speed_percent != last_speed:
                link.preview_lines = lines
                last_speed = link.speed_percent
                targets = "  |  ".join(f"{labels[side]}  {line}" for side, line in lines.items())
                print(f"臂速 {last_speed}%  |  {targets}", flush=True)
            time.sleep(.04)
    except KeyboardInterrupt:
        pass
    finally:
        server.should_exit = True


def main():
    parser = argparse.ArgumentParser(description="OpenArm PICO VR 同侧示教。无参数预览左右手柄。")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true", help="预览手柄，不访问相机或 CAN")
    mode.add_argument("--check", action="store_true", help="只核对数据集和任务，不创建文件")
    mode.add_argument("--check-field", action="store_true", help="核对本次授权及现场配置，不启动 Dora 或硬件")
    mode.add_argument("--live", action="store_true", help="打开双相机示教窗口，现场单独使能")
    parser.add_argument("--input", choices=("pico", "webxr"), default="pico",
                        help="默认使用 OpenArmX 官方 PICO APK，webxr 使用原浏览器入口")
    parser.add_argument("--pico-source", type=IPv4Address, default="192.168.142.1",
                        help="Ubuntu 允许的发送方 IPv4，默认是 Windows 的 VMnet8 地址")
    parser.add_argument("--hand", choices=("left", "right", "both"),
                        help="默认双手预览。左臂现场使用左手柄位姿，右手 A 键调速。")
    parser.add_argument("--dataset", default="left_arm_vr_rgb_dual")
    parser.add_argument("--task", help="新任务的语言指令，续录时可省略")
    args = parser.parse_args()
    if args.input == "pico" and (args.pico_source.is_unspecified or args.pico_source.is_multicast):
        parser.error("请输入单台转发电脑或头显的 IPv4 地址。")
    os.environ.update(OPENARM_VR_INPUT=args.input, OPENARM_PICO_SOURCE=str(args.pico_source))
    if not (args.check or args.check_field or args.live):
        return preview(args.hand or "both")
    if args.hand not in (None, "left"):
        parser.error("本机尚未载入右臂标定，仅支持预览。左臂现场示教仅接收左手柄位姿。")
    name = args.dataset
    if not name.strip() or name in (".", "..") or "/" in name or "\\" in name:
        parser.error("数据集名称须为单个目录名。")
    root = Path(os.environ.get("OPENARM_DATASETS_DIR", ROOT / "datasets")) / name
    template = yaml.safe_load((ROOT / "collection/vr_metadata.yaml").read_text(encoding="utf-8"))
    task = args.task
    if task is None and name == "left_arm_vr_rgb_dual" and not (root / "metadata.yaml").exists():
        task = template["tasks"][0]["prompt"]
    try:
        if root.exists() and not root.is_dir():
            raise ValueError("数据集名已被文件占用")
        prompt = recording_tasks(root, task, template)[0]["prompt"]
    except (ValueError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    source = f"官方 PICO APK · UDP 5100 · 来源 {args.pico_source}" if args.input == "pico" else "WebXR"
    print(f"{source}\n左手柄  →  左臂\n臂速默认 10%，右手 A 键切换 10% / 100%\n数据集 {root}\n任务 {prompt}", flush=True)
    if args.check:
        return
    from follower import read_field_plan, SafetyFault
    try:
        config, plan = read_field_plan(dataset=name, prompt=prompt)
        plan.validate(config)
    except (SafetyFault, OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        if args.check_field:
            parser.exit(2, f"{exc}\n")
        parser.error(str(exc))
    if args.check_field:
        return
    os.environ.update(OPENARM_VR_HAND="left", OPENARM_VR_DATASET=name,
                      OPENARM_VR_PROMPT=prompt)
    os.chdir(ROOT)
    os.execlp("dora", "dora", "run", "dataflow-left-vr.yaml")


if __name__ == "__main__":
    main()
