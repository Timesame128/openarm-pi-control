"""Select the dataset and language instruction for a hand-guided recording."""

import argparse
import os
from pathlib import Path

import yaml


def recording_tasks(dataset, requested, template):
    """Keep the saved task entry, including its description, when resuming."""
    if requested is not None:
        requested = requested.strip()
        if not requested:
            raise ValueError("任务指令不能为空。")
    index = dataset / "metadata.yaml"
    if index.is_file():
        saved = yaml.safe_load(index.read_text(encoding="utf-8")) or {}
        equipment = saved.get("equipment") if isinstance(saved, dict) else None
        if not isinstance(equipment, dict) or equipment.get("id") != template["equipment"]["id"]:
            raise ValueError("这个数据集使用另一种采录方式，请换一个数据集名。")
        tasks = saved.get("tasks")
        if not isinstance(tasks, list) or len(tasks) != 1 or not isinstance(tasks[0], dict):
            raise ValueError("这个数据集没有唯一的已登记任务，请换一个数据集名。")
        prompt = tasks[0].get("prompt")
        if not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("这个数据集的任务指令为空，请核对 metadata.yaml。")
        if requested is not None and requested != prompt:
            raise ValueError(f"该数据集已登记任务「{prompt}」。录制另一项任务时请换 --dataset。")
        return tasks

    episodes = dataset / "episodes"
    if episodes.is_dir() and any(episodes.iterdir()):
        raise ValueError("目录已有片段但缺少 metadata.yaml，无法确认原任务。请另选数据集名。")
    if requested is None:
        raise ValueError("新数据集需要用 --task 填写实际演示的任务。")
    return [dict(template["tasks"][0], prompt=requested)]


def available_recordings(datasets, template):
    """List the registered tasks the hand-guided recorder can resume."""
    recordings = {}
    if not datasets.is_dir():
        return recordings
    for dataset in sorted(datasets.iterdir(), key=lambda path: path.name.casefold()):
        if not dataset.name.strip() or "\\" in dataset.name:
            continue
        try:
            if (dataset / "metadata.yaml").is_file():
                recordings[dataset.name] = recording_tasks(dataset, None, template)[0]["prompt"]
        except (OSError, ValueError, yaml.YAMLError):
            continue
    return recordings


def main():
    parser = argparse.ArgumentParser(
        prog="./teaching/teach.sh",
        description="手拖示教，记录主相机和左腕相机。无参数时沿用默认数据集 left_arm_drag_rgb_dual。",
    )
    parser.add_argument("--dataset", required=True, help="数据集目录名，可含中文和空格。")
    parser.add_argument("--task", help="本次示教的任务指令。续录已保存的数据集时可省略。")
    parser.add_argument("--check", action="store_true", help="只显示保存位置和任务指令。")
    args = parser.parse_args()
    name = args.dataset
    if not name.strip() or name in (".", "..") or "/" in name or "\\" in name:
        parser.error("--dataset 需要一个目录名，不能填写路径。")
    deploy = Path(__file__).resolve().parents[1]
    dataset = Path(os.environ.get("OPENARM_DATASETS_DIR", deploy / "datasets")) / name
    if dataset.exists() and not dataset.is_dir():
        parser.error(f"已有同名文件：{dataset}")
    template = yaml.safe_load((deploy / "collection/drag_metadata.yaml").read_text(encoding="utf-8"))
    try:
        tasks = recording_tasks(dataset, args.task, template)
    except (ValueError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    prompt = tasks[0]["prompt"]
    print(f"数据集  {dataset.resolve()}\n任务    {prompt}", flush=True)
    if not args.check:
        launcher = str(deploy / "run-drag.sh")
        env = dict(os.environ, OPENARM_DRAG_DATASET_NAME=name, OPENARM_DRAG_TASK_PROMPT=prompt)
        os.execve(launcher, [launcher], env)


if __name__ == "__main__":
    main()
