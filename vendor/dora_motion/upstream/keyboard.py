import math
import tkinter as tk

import dora
import pyarrow as pa


# ============================================================
# Constants
# ============================================================

POS_STEP_FINE = 0.01      # Ctrl+1: 1 cm
POS_STEP_FAST = 0.05      # Ctrl+2: 5 cm

ROT_STEP_DEG = 5.0

JOINT_STEP_DEG = 0.5
JOINT_STEP_RAD = math.radians(JOINT_STEP_DEG)

GRIPPER_STEP = 0.05
GRIPPER_MIN = -0.70
GRIPPER_MAX = 0.30


# ============================================================
# Key maps
# ============================================================

CARTESIAN_KEY_MAP = {
    "w": "X +",
    "s": "X -",
    "a": "Y +",
    "d": "Y -",
    "r": "Z +",
    "f": "Z -",
    "j": "Yaw +",
    "l": "Yaw -",
    "g": "Gripper Close",
    "h": "Gripper Open",
}


# Joint:
# Q/A -> J1 +/-
# W/S -> J2 +/-
# E/D -> J3 +/-
# R/F -> J4 +/-
# T/G -> J5 +/-
# Y/H -> J6 +/-
# U/J -> J7 +/-
# I/K -> J8 +/-

JOINT_KEY_MAP = {
    "q": (0, +1),
    "a": (0, -1),

    "w": (1, +1),
    "s": (1, -1),

    "e": (2, +1),
    "d": (2, -1),

    "r": (3, +1),
    "f": (3, -1),

    "t": (4, +1),
    "g": (4, -1),

    "y": (5, +1),
    "h": (5, -1),

    "u": (6, +1),
    "j": (6, -1),

    "i": (7, +1),
    "k": (7, -1),
}


# ============================================================
# Arrow types
# ============================================================

POSE_TYPE = pa.struct(
    [
        (
            "pose",
            pa.list_(pa.float32()),
        ),
    ]
)


QPOS_TYPE = pa.struct(
    [
        (
            "qpos",
            pa.list_(pa.float32()),
        ),
    ]
)


# ============================================================
# Arrow helpers
# ============================================================

def build_pose_output(pose):
    return pa.array(
        [
            {
                "pose": [
                    float(v)
                    for v in pose
                ],
            },
        ],
        type=POSE_TYPE,
    )


def build_qpos_output(qpos):
    return pa.array(
        [
            {
                "qpos": [
                    float(v)
                    for v in qpos
                ],
            },
        ],
        type=QPOS_TYPE,
    )


def _extract_list(
    value,
    field_names,
):
    try:
        data = value.to_pylist()

    except Exception:
        return None

    if not data:
        return None

    row = data[0]

    # --------------------------------------------------------
    # Struct format
    #
    # [{"pose": [...]}]
    # [{"qpos": [...]}]
    # [{"new_position": [...]}]
    # --------------------------------------------------------

    if isinstance(
        row,
        dict,
    ):
        for field_name in field_names:

            values = row.get(
                field_name
            )

            if values is not None:

                try:
                    return [
                        float(v)
                        for v in values
                    ]

                except Exception:
                    return None

        return None

    # --------------------------------------------------------
    # Flat Arrow array
    #
    # [q1, q2, ..., q8]
    # --------------------------------------------------------

    if len(data) == 8:

        try:
            return [
                float(v)
                for v in data
            ]

        except Exception:
            return None

    # --------------------------------------------------------
    # Nested list
    #
    # [[q1, q2, ..., q8]]
    # --------------------------------------------------------

    if isinstance(
        row,
        (
            list,
            tuple,
        ),
    ):

        try:
            return [
                float(v)
                for v in row
            ]

        except Exception:
            return None

    return None


def extract_pose(value):

    pose = _extract_list(
        value,
        (
            "pose",
        ),
    )

    if pose is None:
        return None

    if len(pose) != 8:
        return None

    return pose


def extract_qpos(value):

    qpos = _extract_list(
        value,
        (
            "qpos",
            "new_position",
            "position",
        ),
    )

    if qpos is None:
        return None

    if len(qpos) != 8:
        return None

    return qpos


# ============================================================
# Quaternion helpers
#
# pose:
#
# [
#     x,
#     y,
#     z,
#     qw,
#     qx,
#     qy,
#     qz,
#     gripper,
# ]
# ============================================================

def quat_multiply(
    q1,
    q2,
):

    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2

    return [
        (
            w1 * w2
            - x1 * x2
            - y1 * y2
            - z1 * z2
        ),
        (
            w1 * x2
            + x1 * w2
            + y1 * z2
            - z1 * y2
        ),
        (
            w1 * y2
            - x1 * z2
            + y1 * w2
            + z1 * x2
        ),
        (
            w1 * z2
            + x1 * y2
            - y1 * x2
            + z1 * w2
        ),
    ]


def normalize_quaternion(q):

    norm = math.sqrt(
        sum(
            v * v
            for v in q
        )
    )

    if norm < 1e-12:
        return [
            1.0,
            0.0,
            0.0,
            0.0,
        ]

    return [
        v / norm
        for v in q
    ]


def rotate_about_z(
    pose,
    angle_deg,
):

    angle_rad = math.radians(
        angle_deg
    )

    half = (
        angle_rad
        / 2.0
    )

    q_delta = [
        math.cos(half),
        0.0,
        0.0,
        math.sin(half),
    ]

    q_current = [
        pose[3],
        pose[4],
        pose[5],
        pose[6],
    ]

    # --------------------------------------------------------
    # World Z rotation
    #
    # q_new = q_delta * q_current
    # --------------------------------------------------------

    q_new = quat_multiply(
        q_delta,
        q_current,
    )

    q_new = normalize_quaternion(
        q_new
    )

    pose[3] = q_new[0]
    pose[4] = q_new[1]
    pose[5] = q_new[2]
    pose[6] = q_new[3]


# ============================================================
# Main
# ============================================================

def main():

    node = dora.Node()

    # --------------------------------------------------------
    # Default mode:
    #
    # Cartesian
    # 1 cm
    # --------------------------------------------------------

    control_mode = "cartesian"

    pos_step = POS_STEP_FINE

    # --------------------------------------------------------
    # Cartesian state
    # --------------------------------------------------------

    latest_pose = None

    target_pose = None

    # --------------------------------------------------------
    # 记录上一次 Cartesian 平移命令
    #
    # 用来判断：
    #
    # 1. 是否换轴
    # 2. 是否改变方向
    #
    # 一旦换轴或者反向：
    #
    # target 重新和 latest_pose 对齐
    #
    # 这样：
    #
    # W -> S
    #
    # 第一次 S 就可以立即反向
    # --------------------------------------------------------

    last_cartesian_command = {
        "axis": None,
        "direction": None,
    }

    # --------------------------------------------------------
    # Joint state
    # --------------------------------------------------------

    latest_qpos = None

    joint_target = None

    last_joint_command = {
        "index": None,
        "direction": None,
    }

    running = True

    # ========================================================
    # GUI
    # ========================================================

    root = tk.Tk()

    root.title(
        "OpenArm Dora 键盘控制/遥操作"
    )

    root.geometry(
        "760x620"
    )

    # --------------------------------------------------------
    # Title
    # --------------------------------------------------------

    title_label = tk.Label(
        root,
        text=(
            "OpenArm Dora "
            "键盘控制 / 遥操作"
        ),
        font=(
            "Arial",
            16,
            "bold",
        ),
    )

    title_label.pack(
        pady=10
    )

    # --------------------------------------------------------
    # Mode label
    # --------------------------------------------------------

    mode_label = tk.Label(
        root,
        text=(
            "当前模式："
            "Cartesian 1 cm"
        ),
        font=(
            "Arial",
            13,
            "bold",
        ),
    )

    mode_label.pack(
        pady=5
    )

    # --------------------------------------------------------
    # Help
    # --------------------------------------------------------

    help_label = tk.Label(
        root,
        text=(
            "模式切换：\n"
            "Ctrl+0 = Joint 模式\n"
            "Ctrl+1 = Cartesian 1 cm\n"
            "Ctrl+2 = Cartesian 5 cm\n"
            "\n"
            "Cartesian：\n"
            "W/S = X ±\n"
            "A/D = Y ±\n"
            "R/F = Z ±\n"
            "J/L = 绕世界 Z 轴旋转 ±5°\n"
            "G/H = 夹爪闭合 / 张开\n"
            "\n"
            "Joint：\n"
            "正向：Q W E R T Y U I → J1~J8\n"
            "负向：A S D F G H J K → J1~J8\n"
            "\n"
            "ESC = 退出"
        ),
        justify="left",
        font=(
            "Arial",
            11,
        ),
    )

    help_label.pack(
        padx=20,
        pady=8,
        anchor="w",
    )

    # --------------------------------------------------------
    # Status
    # --------------------------------------------------------

    status = tk.Label(
        root,
        text=(
            "等待 Dora 数据..."
        ),
        font=(
            "Arial",
            11,
        ),
        fg="blue",
    )

    status.pack(
        pady=6
    )

    # --------------------------------------------------------
    # Cartesian target display
    # --------------------------------------------------------

    pose_label = tk.Label(
        root,
        text=(
            "Cartesian target: --"
        ),
        justify="left",
        font=(
            "Courier",
            11,
        ),
    )

    pose_label.pack(
        pady=6
    )

    # --------------------------------------------------------
    # Joint target display
    # --------------------------------------------------------

    joint_label = tk.Label(
        root,
        text=(
            "Joint target: --"
        ),
        justify="left",
        font=(
            "Courier",
            10,
        ),
    )

    joint_label.pack(
        pady=6
    )

    # ========================================================
    # GUI update
    # ========================================================

    def update_pose_label():

        if target_pose is None:

            pose_label.config(
                text=(
                    "Cartesian target: --"
                )
            )

            return

        pose_label.config(
            text=(
                "Cartesian target\n"
                f"X = "
                f"{target_pose[0]:+.3f} m\n"
                f"Y = "
                f"{target_pose[1]:+.3f} m\n"
                f"Z = "
                f"{target_pose[2]:+.3f} m\n"
                f"Gripper = "
                f"{target_pose[7]:+.3f}"
            )
        )

    def update_joint_label():

        if joint_target is None:

            joint_label.config(
                text=(
                    "Joint target: --"
                )
            )

            return

        values_deg = [
            math.degrees(v)
            for v in joint_target
        ]

        joint_label.config(
            text=(
                "Joint target (deg)\n"
                + "  ".join(
                    (
                        f"J{i + 1}="
                        f"{v:+.1f}"
                    )
                    for i, v
                    in enumerate(
                        values_deg
                    )
                )
            )
        )

    # ========================================================
    # Mode switching
    # ========================================================

    def set_joint_mode():

        nonlocal control_mode

        nonlocal joint_target

        control_mode = "joint"

        # ----------------------------------------------------
        # Reset Cartesian command history
        # ----------------------------------------------------

        last_cartesian_command[
            "axis"
        ] = None

        last_cartesian_command[
            "direction"
        ] = None

        # ----------------------------------------------------
        # Reset Joint command history
        # ----------------------------------------------------

        last_joint_command[
            "index"
        ] = None

        last_joint_command[
            "direction"
        ] = None

        # ----------------------------------------------------
        # Enter Joint mode from actual position
        # ----------------------------------------------------

        if latest_qpos is not None:

            joint_target = (
                latest_qpos.copy()
            )

        mode_label.config(
            text=(
                "当前模式：Joint "
                f"({JOINT_STEP_DEG:.1f}°/次)"
            )
        )

        status.config(
            text=(
                "CONTROL MODE -> JOINT"
            )
        )

        update_joint_label()

        print(
            "CONTROL MODE -> JOINT",
            flush=True,
        )

    def set_cartesian_mode(step):

        nonlocal control_mode

        nonlocal pos_step

        nonlocal target_pose

        control_mode = "cartesian"

        pos_step = step

        # ----------------------------------------------------
        # Reset Joint command history
        # ----------------------------------------------------

        last_joint_command[
            "index"
        ] = None

        last_joint_command[
            "direction"
        ] = None

        # ----------------------------------------------------
        # Reset Cartesian command history
        # ----------------------------------------------------

        last_cartesian_command[
            "axis"
        ] = None

        last_cartesian_command[
            "direction"
        ] = None

        # ----------------------------------------------------
        # Re-align Cartesian target
        # ----------------------------------------------------

        if latest_pose is not None:

            target_pose = (
                latest_pose.copy()
            )

            node.send_output(
                "target_right",
                build_pose_output(
                    target_pose
                ),
            )

        # ----------------------------------------------------
        # GUI text
        # ----------------------------------------------------

        if abs(
            step
            - POS_STEP_FINE
        ) < 1e-9:

            mode_text = (
                "Cartesian 1 cm 精细模式"
            )

        else:

            mode_text = (
                "Cartesian 5 cm 快速模式"
            )

        mode_label.config(
            text=(
                "当前模式："
                + mode_text
            )
        )

        status.config(
            text=(
                "CONTROL MODE -> "
                + mode_text.upper()
            )
        )

        update_pose_label()

        print(
            (
                "CONTROL MODE -> "
                + mode_text.upper()
            ),
            flush=True,
        )

    # ========================================================
    # Keyboard handler
    # ========================================================

    # --------------------------------------------------------
    # Prevent Linux/Tk keyboard auto-repeat
    # --------------------------------------------------------

    KEY_RELEASE_DELAY_MS = 80

    pressed_keys = set()

    release_jobs = {}

    def finalize_key_release(key):

        pressed_keys.discard(
            key
        )

        release_jobs.pop(
            key,
            None,
        )

    def on_key_release(event):

        key = (
            event.keysym.lower()
        )

        old_job = release_jobs.pop(
            key,
            None,
        )

        if old_job is not None:

            try:

                root.after_cancel(
                    old_job
                )

            except tk.TclError:

                pass

        release_jobs[key] = (
            root.after(
                KEY_RELEASE_DELAY_MS,
                (
                    lambda k=key:
                    finalize_key_release(k)
                ),
            )
        )

    def on_key_press(event):

        nonlocal running

        nonlocal target_pose

        nonlocal joint_target

        key = (
            event.keysym.lower()
        )

        # ----------------------------------------------------
        # Linux / X11 自动重复：
        #
        # KeyRelease
        # ->
        # KeyPress
        #
        # 如果紧跟着再次 KeyPress，
        # 取消刚才的延迟释放。
        # ----------------------------------------------------

        release_job = (
            release_jobs.pop(
                key,
                None,
            )
        )

        if release_job is not None:

            try:

                root.after_cancel(
                    release_job
                )

            except tk.TclError:

                pass

        # ----------------------------------------------------
        # 同一个物理按键还没有真正松开：
        #
        # 后续 KeyPress 全部忽略
        # ----------------------------------------------------

        if key in pressed_keys:

            return

        # ----------------------------------------------------
        # 第一次真正按下
        # ----------------------------------------------------

        pressed_keys.add(
            key
        )

        # ====================================================
        # ESC
        # ====================================================

        if key == "escape":

            running = False

            try:

                root.destroy()

            except tk.TclError:

                pass

            return

        # ----------------------------------------------------
        # Ctrl+0 / Ctrl+1 / Ctrl+2
        #
        # 由后面的专门 bind 处理。
        #
        # 不要把它们作为普通按键动作。
        # ----------------------------------------------------

        if (
            (
                event.state
                & 0x0004
            )
            and
            key in {
                "0",
                "1",
                "2",
            }
        ):

            return

        # ====================================================
        # JOINT MODE
        # ====================================================

        if control_mode == "joint":

            if key not in JOINT_KEY_MAP:

                return

            # ------------------------------------------------
            # Must have actual qpos
            # ------------------------------------------------

            if latest_qpos is None:

                status.config(
                    text=(
                        "尚未收到 "
                        "MuJoCo 当前关节角"
                    )
                )

                return

            # ------------------------------------------------
            # Resolve selected joint
            # ------------------------------------------------

            joint_index, direction = (
                JOINT_KEY_MAP[key]
            )

            # ------------------------------------------------
            # Persistent Joint target:
            #
            # Ctrl+0 / first initialization synchronizes
            # joint_target to the latest REAL qpos.
            #
            # After that, each key press changes ONLY the
            # selected joint in the existing command target.
            #
            # Non-selected joints keep their previous target
            # instead of accepting gravity sag as a new target.
            # ------------------------------------------------

            if joint_target is None:

                joint_target = (
                    latest_qpos.copy()
                )

            # ------------------------------------------------
            # Apply Joint-mode safety limit.
            #
            # J8 is the gripper.  Use the same conservative
            # range as Cartesian gripper control.
            # ------------------------------------------------
            
            if joint_index == 7:
            
                joint_target[7] = min(
                    GRIPPER_MAX,
                    max(
                        GRIPPER_MIN,
                        joint_target[7]
                        + direction
                        * JOINT_STEP_RAD,
                    ),
                )
            
            else:
            
                joint_target[
                    joint_index
                ] += (
                    direction
                    * JOINT_STEP_RAD
                )

            last_joint_command[
                "index"
            ] = joint_index

            last_joint_command[
                "direction"
            ] = direction

            # ------------------------------------------------
            # Send directly to MuJoCo
            # ------------------------------------------------

            node.send_output(
                "move_position_right",
                build_qpos_output(
                    joint_target
                ),
            )

            sign = (
                "+"
                if direction > 0
                else "-"
            )

            status.config(
                text=(
                    f"{key.upper()} → "
                    f"J{joint_index + 1} "
                    f"{sign}"
                    f"{JOINT_STEP_DEG:.1f}°"
                )
            )

            update_joint_label()

            # ------------------------------------------------
            # Diagnostic
            # ------------------------------------------------

            errors_deg = [
                math.degrees(
                    t - a
                )
                for t, a
                in zip(
                    joint_target,
                    latest_qpos,
                )
            ]

            print(
                (
                    f"{key.upper()} -> "
                    f"J{joint_index + 1} "
                    f"{sign}"
                    f"{JOINT_STEP_DEG:.1f} deg"
                ),
                flush=True,
            )

            print(
                (
                    "  actual_deg = ["
                    + ", ".join(
                        (
                            f"{math.degrees(v):+.2f}"
                        )
                        for v
                        in latest_qpos
                    )
                    + "]"
                ),
                flush=True,
            )

            print(
                (
                    "  target_deg = ["
                    + ", ".join(
                        (
                            f"{math.degrees(v):+.2f}"
                        )
                        for v
                        in joint_target
                    )
                    + "]"
                ),
                flush=True,
            )

            print(
                (
                    "  error_deg  = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v
                        in errors_deg
                    )
                    + "]"
                ),
                flush=True,
            )

            return

        # ====================================================
        # CARTESIAN MODE
        # ====================================================

        if key not in CARTESIAN_KEY_MAP:

            return

        # ----------------------------------------------------
        # Need FK pose
        # ----------------------------------------------------

        if latest_pose is None:

            status.config(
                text=(
                    "尚未收到 "
                    "FK 当前姿态"
                )
            )

            return

        # ----------------------------------------------------
        # First Cartesian target
        # ----------------------------------------------------

        if target_pose is None:

            target_pose = (
                latest_pose.copy()
            )

        # ----------------------------------------------------
        # Translation map
        #
        # axis:
        #
        # 0 -> X
        # 1 -> Y
        # 2 -> Z
        #
        # direction:
        #
        # +1 / -1
        # ----------------------------------------------------

        translation_map = {
            "w": (
                0,
                +1,
            ),
            "s": (
                0,
                -1,
            ),
            "a": (
                1,
                +1,
            ),
            "d": (
                1,
                -1,
            ),
            "r": (
                2,
                +1,
            ),
            "f": (
                2,
                -1,
            ),
        }

        # ====================================================
        # Cartesian translation
        # ====================================================

        if key in translation_map:

            axis, direction = (
                translation_map[key]
            )

            # ------------------------------------------------
            # 关键修改
            #
            # 同方向连续按：
            #
            #     继续在上一次 target 上累加。
            #
            # 换轴或改变方向：
            #
            #     先重新使用 latest_pose，
            #     再执行新的一个步长。
            #
            #
            # 举例：
            #
            # W
            # -> actual X + 1 cm
            #
            # W
            # -> previous target + 1 cm
            #
            # S
            # -> actual X - 1 cm
            #
            #
            # 因此第一次 S 就会形成反向目标。
            # ------------------------------------------------

            if (
                last_cartesian_command[
                    "axis"
                ]
                != axis

                or

                last_cartesian_command[
                    "direction"
                ]
                != direction
            ):

                target_pose = (
                    latest_pose.copy()
                )

            target_pose[
                axis
            ] += (
                direction
                * pos_step
            )

            last_cartesian_command[
                "axis"
            ] = axis

            last_cartesian_command[
                "direction"
            ] = direction

        # ====================================================
        # Rotation +
        # ====================================================

        elif key == "j":

            target_pose = (
                latest_pose.copy()
            )

            rotate_about_z(
                target_pose,
                ROT_STEP_DEG,
            )

            last_cartesian_command[
                "axis"
            ] = None

            last_cartesian_command[
                "direction"
            ] = None

        # ====================================================
        # Rotation -
        # ====================================================

        elif key == "l":

            target_pose = (
                latest_pose.copy()
            )

            rotate_about_z(
                target_pose,
                -ROT_STEP_DEG,
            )

            last_cartesian_command[
                "axis"
            ] = None

            last_cartesian_command[
                "direction"
            ] = None

        # ====================================================
        # Gripper close
        # ====================================================

        elif key == "g":

            target_pose[7] = max(
                GRIPPER_MIN,
                (
                    target_pose[7]
                    - GRIPPER_STEP
                ),
            )

            last_cartesian_command[
                "axis"
            ] = None

            last_cartesian_command[
                "direction"
            ] = None

        # ====================================================
        # Gripper open
        # ====================================================

        elif key == "h":

            target_pose[7] = min(
                GRIPPER_MAX,
                (
                    target_pose[7]
                    + GRIPPER_STEP
                ),
            )

            last_cartesian_command[
                "axis"
            ] = None

            last_cartesian_command[
                "direction"
            ] = None

        # ====================================================
        # Send Cartesian target to IK
        # ====================================================

        node.send_output(
            "target_right",
            build_pose_output(
                target_pose
            ),
        )

        status.config(
            text=(
                f"{key.upper()} → "
                f"{CARTESIAN_KEY_MAP[key]} "
                f"| "
                f"{pos_step * 100:.0f} cm"
            )
        )

        update_pose_label()

        print(
            (
                f"{key.upper()} -> "
                f"{CARTESIAN_KEY_MAP[key]} | "
                f"step="
                f"{pos_step:.3f} m | "
                f"target="
                f"{target_pose}"
            ),
            flush=True,
        )

    # ========================================================
    # Key bindings
    # ========================================================

    root.bind(
        "<KeyPress>",
        on_key_press,
    )

    root.bind(
        "<KeyRelease>",
        on_key_release,
    )

    # --------------------------------------------------------
    # Ctrl+0:
    #
    # Joint mode
    # --------------------------------------------------------

    root.bind(
        "<Control-Key-0>",
        (
            lambda event:
            set_joint_mode()
        ),
    )

    # --------------------------------------------------------
    # Ctrl+1:
    #
    # Cartesian 1 cm
    # --------------------------------------------------------

    root.bind(
        "<Control-Key-1>",
        (
            lambda event:
            set_cartesian_mode(
                POS_STEP_FINE
            )
        ),
    )

    # --------------------------------------------------------
    # Ctrl+2:
    #
    # Cartesian 5 cm
    # --------------------------------------------------------

    root.bind(
        "<Control-Key-2>",
        (
            lambda event:
            set_cartesian_mode(
                POS_STEP_FAST
            )
        ),
    )

    root.focus_force()

    # ========================================================
    # Dora event loop
    # ========================================================

    try:

        for event in node:

            if not running:

                break

            if (
                event["type"]
                != "INPUT"
            ):

                continue

            event_id = (
                event["id"]
            )

            # =================================================
            # FK current pose
            # =================================================

            if event_id == "initial_pose":

                pose = extract_pose(
                    event["value"]
                )

                if pose is not None:

                    latest_pose = pose

                    # -----------------------------------------
                    # 第一次收到 FK 时初始化 target
                    # -----------------------------------------

                    if (
                        control_mode
                        == "cartesian"

                        and

                        target_pose
                        is None
                    ):

                        target_pose = (
                            pose.copy()
                        )

                        status.config(
                            text=(
                                "已收到初始姿态，"
                                "可以控制"
                            )
                        )

                        update_pose_label()

            # =================================================
            # Current qpos
            # =================================================

            elif event_id == "current_position":

                qpos = extract_qpos(
                    event["value"]
                )

                if qpos is not None:

                    latest_qpos = qpos

                    # -----------------------------------------
                    # Joint 模式：
                    #
                    # latest_qpos 始终更新；
                    #
                    # joint_target 只在没有初始化时
                    # 使用当前 qpos 建立。
                    # -----------------------------------------

                    if (
                        control_mode
                        == "joint"

                        and

                        joint_target
                        is None
                    ):

                        joint_target = (
                            qpos.copy()
                        )

                        update_joint_label()

            # =================================================
            # IK output
            # =================================================

            elif event_id == "ik_position_right":

                qpos = extract_qpos(
                    event["value"]
                )

                # ---------------------------------------------
                # Cartesian 模式：
                #
                # keyboard
                # ->
                # target_right
                # ->
                # IK
                # ->
                # ik_position_right
                # ->
                # move_position_right
                # ->
                # MuJoCo
                # ---------------------------------------------

                if (
                    qpos is not None

                    and

                    control_mode
                    == "cartesian"
                ):

                    # -----------------------------------------
                    # Diagnostic
                    # -----------------------------------------

                    if latest_qpos is not None:

                        delta_deg = [
                            math.degrees(
                                t - a
                            )
                            for t, a
                            in zip(
                                qpos,
                                latest_qpos,
                            )
                        ]

                        print(
                            (
                                "IK actual_deg = ["
                                + ", ".join(
                                    (
                                        f"{math.degrees(v):+.2f}"
                                    )
                                    for v
                                    in latest_qpos
                                )
                                + "]"
                            ),
                            flush=True,
                        )

                        print(
                            (
                                "IK target_deg = ["
                                + ", ".join(
                                    (
                                        f"{math.degrees(v):+.2f}"
                                    )
                                    for v
                                    in qpos
                                )
                                + "]"
                            ),
                            flush=True,
                        )

                        print(
                            (
                                "IK delta_deg  = ["
                                + ", ".join(
                                    f"{v:+.2f}"
                                    for v
                                    in delta_deg
                                )
                                + "]  max="
                                + (
                                    f"{max(abs(v) for v in delta_deg):.2f} "
                                    "deg"
                                )
                            ),
                            flush=True,
                        )

                    # -----------------------------------------
                    # Forward IK output to MuJoCo
                    # -----------------------------------------

                    node.send_output(
                        "move_position_right",
                        build_qpos_output(
                            qpos
                        ),
                    )

            # =================================================
            # Tk update
            # =================================================

            try:

                root.update_idletasks()

                root.update()

            except tk.TclError:

                break

    # ========================================================
    # Cleanup
    # ========================================================

    finally:

        try:

            root.destroy()

        except tk.TclError:

            pass


# ============================================================
# Entry
# ============================================================

if __name__ == "__main__":

    main()
