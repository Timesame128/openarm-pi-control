# Adapted 2026-11-11 from the pinned classmate native keyboard.
# Original Apache-2.0 licensing is retained in the project LICENSE.
import math
import time
import tkinter as tk
import dora
import pyarrow as pa

POS_STEP_FINE = 0.005
MAX_TARGET_OFFSET_M = 0.005
MAX_FEEDBACK_AGE_NS = 200_000_000
KEY_RELEASE_DELAY_MS = 30
CARTESIAN_KEY_MAP = {"w": "X +", "s": "X -", "a": "Y +", "d": "Y -", "r": "Z +", "f": "Z -"}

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


def main():
    node = dora.Node()
    latest_pose = latest_qpos = target_pose = anchor_pose = None
    pose_ns = qpos_ns = 0
    epoch = None
    captured_qpos = None
    command_seq = 0
    pending_seq = None
    start_sent = finished = False
    running = True
    last_cartesian_command = {"axis": None, "direction": None}

    # Keep the original native Tk window and labels, with this profile's controls.
    root = tk.Tk()
    root.title("OpenArm Dora - Native Left Cartesian")
    root.geometry("760x620")
    tk.Label(root, text="OpenArm Dora Keyboard / Teleoperation", font=("Arial",16,"bold")).pack(pady=10)
    tk.Label(root, text="LEFT Cartesian: 5 mm TARGET offset", font=("Arial",13,"bold")).pack(pady=5)
    tk.Label(root, text=("Enter = request one new session (hardware qualification required)\n"
        "W/S = X +/- (W forward in model frame), A/D = Y +/-, R/F = Z +/-\n"
        "One target per key press. Release only clears debounce. Smoother then holds.\n"
        "5 mm total target radius around session initial pose. Gripper/orientation held.\n"
        "Ctrl+0/1/2, J/L, G/H/I/K disabled. No Joint mode.\n"
        "Escape / close = request return to captured start, then HOLD.\n"
        "A request is not confirmation of physical return or safe power-off."),
        justify="left", font=("Arial",11)).pack(padx=20,pady=8,anchor="w")
    status = tk.Label(root,text="Waiting. No motion command before explicit session start.",font=("Arial",11),fg="blue")
    status.pack(pady=6)
    pose_label = tk.Label(root,text="Cartesian target: --",justify="left",font=("Courier",11))
    pose_label.pack(pady=6)

    def update_pose_label():
        if target_pose is not None:
            pose_label.config(text=(f"Cartesian target\nX={target_pose[0]:+.3f} m\n"
                f"Y={target_pose[1]:+.3f} m\nZ={target_pose[2]:+.3f} m\n"
                f"Gripper held={target_pose[7]:+.3f}"))

    def finish():
        nonlocal running, finished, target_pose, pending_seq
        if not finished:
            finished = True
            target_pose = pending_seq = None
            # Even when no active epoch is known, send explicit intent. Follower
            # must reject unmatched epochs; it remains the owner of stop safety.
            node.send_output("finish_return", pa.array([True]), {"start_epoch": epoch or ""})
        running = False
        try:
            root.destroy()
        except tk.TclError:
            pass

    def fresh(timestamp):
        return 0 <= time.time_ns() - timestamp <= MAX_FEEDBACK_AGE_NS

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
        nonlocal target_pose, command_seq, pending_seq, start_sent
        key = event.keysym.lower()
        release_job = release_jobs.pop(key, None)
        if release_job is not None:
            try:
                root.after_cancel(release_job)
            except tk.TclError:
                pass
        if key in pressed_keys:
            return
        pressed_keys.add(key)
        if key == "escape":
            finish()
            return
        if finished or not running:
            return
        if key == "return":
            if not start_sent:
                start_sent = True
                node.send_output("command", pa.array(["start"]))
                status.config(text="Start requested; awaiting validated current session feedback.")
            return
        if event.state & 0x0004 or key not in CARTESIAN_KEY_MAP:
            return
        if epoch is None or latest_pose is None or latest_qpos is None or anchor_pose is None:
            status.config(text="Waiting for active session and matching FK / qpos.")
            return
        if not fresh(pose_ns) or not fresh(qpos_ns):
            status.config(text="Stale feedback: target rejected.")
            return
        if pending_seq is not None:
            status.config(text="Waiting for previous IK result; target not queued.")
            return
        translation_map = {"w": (0,+1), "s": (0,-1), "a": (1,+1), "d": (1,-1), "r": (2,+1), "f": (2,-1)}
        axis, direction = translation_map[key]
        # Preserve native per-press accumulation / changed-direction resync,
        # but never allow its unbounded accumulation in this first-test profile.
        same = last_cartesian_command == {"axis":axis, "direction":direction}
        candidate = (target_pose if same and target_pose is not None else latest_pose).copy()
        candidate[axis] += direction * POS_STEP_FINE
        candidate[3:] = anchor_pose[3:]
        distance = math.sqrt(sum((candidate[i]-anchor_pose[i])**2 for i in range(3)))
        if distance > MAX_TARGET_OFFSET_M + 1e-9:
            status.config(text="5 mm session target envelope reached; target rejected.")
            return
        target_pose = candidate
        last_cartesian_command.update(axis=axis,direction=direction)
        command_seq += 1
        pending_seq = command_seq
        node.send_output("target_right", build_pose_output(target_pose),
            {"start_epoch":epoch, "command_seq":command_seq, "sample_time_ns":min(pose_ns,qpos_ns)})
        update_pose_label()
        status.config(text=f"{key.upper()} -> {CARTESIAN_KEY_MAP[key]}: 5 mm TARGET offset, not measured motion.")

    root.bind("<KeyPress>", on_key_press)
    root.bind("<KeyRelease>", on_key_release)
    root.protocol("WM_DELETE_WINDOW", finish)
    root.focus_force()
    try:
        for event in node:
            if not running:
                break
            if event["type"] == "STOP":
                finish()
                break
            if event["type"] != "INPUT":
                continue
            event_id = event["id"]
            metadata = event.get("metadata", {})
            if event_id == "session":
                row = event["value"].to_pylist()[0]
                new_epoch, phase = row.get("start_epoch"), row.get("phase")
                if phase in {"idle", "ready"} and epoch is None:
                    continue
                if phase == "active" and isinstance(new_epoch,str) and new_epoch and not finished:
                    if epoch is None:
                        capture = row.get("captured_qpos")
                        capture_ns = row.get("captured_sample_time_ns")
                        if (not isinstance(capture,list) or len(capture)!=8
                            or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in capture)
                            or not isinstance(capture_ns,int) or capture_ns<=0):
                            finished = True
                            continue
                        captured_qpos = [float(x) for x in capture]
                        epoch = new_epoch
                        latest_pose = latest_qpos = target_pose = anchor_pose = None
                        pose_ns = qpos_ns = 0
                    elif epoch != new_epoch:
                        # New epoch requires a new process, not stale target reuse.
                        finished = True
                        target_pose = pending_seq = None
                else:
                    finished = True
                    target_pose = pending_seq = None
                    status.config(text=f"Session {phase}: target input locked; follower owns return / hold.")
            elif event_id == "captured_pose":
                reference = extract_pose(event["value"])
                if (epoch and not finished and metadata.get("start_epoch")==epoch
                    and captured_qpos is not None and anchor_pose is None
                    and reference is not None and all(math.isfinite(x) for x in reference)):
                    anchor_pose = reference.copy()
                    anchor_pose[7] = captured_qpos[7]
                    target_pose = anchor_pose.copy()
                    update_pose_label()
            elif event_id in {"initial_pose", "current_position"}:
                stamp = metadata.get("sample_time_ns", 0)
                if epoch and not finished and metadata.get("start_epoch") == epoch and fresh(stamp):
                    values = extract_pose(event["value"]) if event_id == "initial_pose" else extract_qpos(event["value"])
                    if values is not None and all(math.isfinite(x) for x in values):
                        if event_id == "initial_pose":
                            latest_pose, pose_ns = values, stamp
                        else:
                            latest_qpos, qpos_ns = values, stamp
            elif event_id == "ik_position_right":
                qpos = extract_qpos(event["value"])
                if (not finished and epoch and pending_seq is not None
                    and metadata.get("start_epoch") == epoch
                    and metadata.get("command_seq") == pending_seq
                    and fresh(metadata.get("sample_time_ns",0))):
                    pending_seq = None
                    if qpos is not None and all(math.isfinite(x) for x in qpos) and anchor_pose:
                        qpos[7] = anchor_pose[7]
                        node.send_output("move_position_right",build_qpos_output(qpos),metadata)
            try:
                root.update_idletasks()
                root.update()
            except tk.TclError:
                finish()
                break
    finally:
        finish()

if __name__ == "__main__":
    main()
