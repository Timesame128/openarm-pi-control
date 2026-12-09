"""Validate the prompt and acquisition method before resuming an episode dataset."""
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
