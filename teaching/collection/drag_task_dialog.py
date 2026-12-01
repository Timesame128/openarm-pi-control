"""Ubuntu desktop entry for starting or resuming a hand-guided dataset."""

import os
from pathlib import Path
import subprocess

import gi
import yaml

gi.require_version("Gtk", "3.0")
from gi.repository import Gtk

from drag_task import available_recordings


DEFAULT_DATASET = "夹取放置"
DEFAULT_TASK = "夹取目标物品并放到指定位置。"


def choose_task(deploy):
    site = Path(os.environ.get("OPENARM_ROBOT_ROOT", Path.home() / "openarm_reproduce_20261017"))
    launcher = str(deploy / "teach.sh")
    template = yaml.safe_load((deploy / "collection/drag_metadata.yaml").read_text(encoding="utf-8"))
    saved = available_recordings(Path(os.environ.get("OPENARM_DATASETS_DIR", deploy / "datasets")), template)

    dialog = Gtk.Dialog(title="OpenArm 手拖示教")
    dialog.add_button("取消", Gtk.ResponseType.CANCEL)
    dialog.add_button("打开并授权本次会话", Gtk.ResponseType.OK)
    grid = Gtk.Grid(column_spacing=12, row_spacing=12, margin=16)
    dialog.get_content_area().add(grid)

    names = Gtk.ComboBoxText.new_with_entry()
    for name in saved:
        names.append_text(name)
    name_entry = names.get_child()
    name_entry.set_width_chars(38)
    name_entry.set_placeholder_text("选择已有数据集，或输入新名称。留空使用「夹取放置」")

    tasks = Gtk.Stack()
    new_task = Gtk.Entry()
    new_task.set_placeholder_text(DEFAULT_TASK)
    saved_task = Gtk.Entry(editable=False)
    tasks.add_named(new_task, "new")
    tasks.add_named(saved_task, "saved")

    def show_instruction(entry):
        name = entry.get_text() or DEFAULT_DATASET
        if name in saved:
            saved_task.set_text(saved[name])
            tasks.set_visible_child_name("saved")
        else:
            tasks.set_visible_child_name("new")

    profile = Gtk.ComboBoxText()
    profile.append_text("默认配置")
    profile.append_text("本次取放全程符合已核验条件")
    profile.set_active(0)
    for row, (label, widget) in enumerate((("数据集（可续录）", names), ("任务指令", tasks), ("现场配置", profile))):
        grid.attach(Gtk.Label(label=label, xalign=0), 0, row, 1, 1)
        grid.attach(widget, 1, row, 1, 1)

    name_entry.connect("changed", show_instruction)
    dialog.show_all()
    show_instruction(name_entry)
    try:
        while dialog.run() == Gtk.ResponseType.OK:
            name = name_entry.get_text() or DEFAULT_DATASET
            command = [launcher, "--dataset=" + name]
            if name not in saved:
                command.append("--task=" + (new_task.get_text() or DEFAULT_TASK))
            check = subprocess.run([*command, "--check"], capture_output=True, text=True)
            if check.returncode == 0:
                config = (Path(os.environ.get("OPENARM_FIELD_CONFIG", site / "示教采录/当前手拖现场配置.yaml"))
                          if profile.get_active() == 1 else deploy / "configs/left-safe-native.yaml")
                return command, config
            error = Gtk.MessageDialog(transient_for=dialog, modal=True, message_type=Gtk.MessageType.ERROR,
                                      buttons=Gtk.ButtonsType.CLOSE, text="无法打开手拖示教")
            error.format_secondary_text((check.stderr or check.stdout).strip())
            error.run()
            error.destroy()
    finally:
        dialog.destroy()
    return None


if __name__ == "__main__":
    selected = choose_task(Path(__file__).resolve().parents[1])
    if selected is not None:
        command, config = selected
        env = dict(os.environ, OPENARM_LEFT_CONFIG=str(config), OPENARM_LEFT_HARDWARE_AUTHORIZED="1")
        os.execve(command[0], command, env)
