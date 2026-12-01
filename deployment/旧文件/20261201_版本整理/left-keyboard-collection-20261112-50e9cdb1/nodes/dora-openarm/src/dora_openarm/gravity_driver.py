import logging
import pathlib
import time
import math

import mujoco
import numpy as np
import openarm_can as oa
import openarm_driver
from openarm_driver import driver as base_driver


logger = logging.getLogger(__name__)


class GravityHandover:
    """
    OpenArm driver with MuJoCo gravity feedforward.

    当前验证阶段：

    1. 原始 OpenArm startup 全程保持 0 Nm gravity FF。
    2. startup 返回后，锁住外部 keyboard/smoother 运动命令。
    3. 用正常 request_position 的 fresh qpos 做非阻塞稳定检测。
    4. SETTLED 后执行第一次真实 25% bumpless handover：

           q_cmd(alpha) = q_base - alpha * tau_ff / Kp
           tau(alpha)   = alpha * tau_ff

       alpha 在 2 s 内通过 smoothstep 从 0 -> 1。

    5. handover 完成后，继续显式 HOLD 最终 q_cmd + FF。
    6. 本轮验证不允许键盘运动，避免引入第二个变量。
    """

    GRAVITY_TORQUE_LIMIT_NM = 3.0
    POSITION_CORRECTION_SLEW_DEG_S = 0.20
    J4_TRIM_RELEASE_DEG_S = 0.50
    J4_TRIM_STEP_DEG = 0.02

    # ========================================================
    # Startup settle detector
    # ========================================================

    STARTUP_SETTLE_VEL_DEG_S = 0.5
    STARTUP_SETTLE_HOLD_S = 0.75
    STARTUP_SETTLE_TIMEOUT_S = 8.0
    STARTUP_SETTLE_SOURCE = "qpos-delta"

    # ========================================================
    # REAL 50% validation handover
    # ========================================================

    HANDOVER_DURATION_S = 2.0

    # 50% validation allows gravity scale up to 55%.
    HANDOVER_VALIDATION_MAX_SCALE = 0.70

    # 25% 时 J1/J4 预计约为 1.0~1.1 Nm。
    HANDOVER_VALIDATION_MAX_FF_NM = 2.95

    # 25% 时预计：
    # J1 shift ~0.25 deg
    # J4 shift ~0.33 deg
    # J6 shift ~0.24 deg
    HANDOVER_MAX_COMMAND_SHIFT_DEG = 1.05

    # handover 过程中真实机械臂异常运动阈值。
    HANDOVER_MAX_EST_VEL_DEG_S = 3.0
    HANDOVER_MAX_DISPLACEMENT_DEG = 1.0

    HANDOVER_LOG_INTERVAL_S = 0.25
    HANDOVER_HOLD_LOG_INTERVAL_S = 0.50

    def _initialize_gravity(self, arm_side, gravity_model, gravity_scale, gravity_dry_run):
        self._gravity_arm_side = arm_side
        if gravity_model is None:
            raise ValueError(
                "gravity_model must be provided"
            )

        self.gravity_model_path = pathlib.Path(
            gravity_model
        ).resolve()

        if not self.gravity_model_path.exists():
            raise FileNotFoundError(
                "Gravity model not found: "
                f"{self.gravity_model_path}"
            )

        self.gravity_scale = float(
            gravity_scale
        )

        if not (
            0.0
            <= self.gravity_scale
            <= 1.0
        ):
            raise ValueError(
                "gravity_scale must be "
                "between 0.0 and 1.0"
            )

        self.gravity_dry_run = bool(
            gravity_dry_run
        )

        # ====================================================
        # MuJoCo model
        # ====================================================

        self._gravity_model = (
            mujoco.MjModel.from_xml_path(
                str(
                    self.gravity_model_path
                )
            )
        )

        self._gravity_data = (
            mujoco.MjData(
                self._gravity_model
            )
        )

        if arm_side == "right_arm":
            prefix = "openarm_right"

        elif arm_side == "left_arm":
            prefix = "openarm_left"

        else:
            raise ValueError(
                f"Unsupported arm_side: "
                f"{arm_side}"
            )

        # ====================================================
        # Arm joint mapping
        # ====================================================

        self._gravity_qpos_adrs = []
        self._gravity_dof_adrs = []

        for joint_index in range(
            1,
            8,
        ):
            joint_name = (
                f"{prefix}_joint"
                f"{joint_index}"
            )

            joint_id = (
                mujoco.mj_name2id(
                    self._gravity_model,
                    mujoco.mjtObj.mjOBJ_JOINT,
                    joint_name,
                )
            )

            if joint_id < 0:
                raise RuntimeError(
                    "Joint not found in "
                    "MuJoCo model: "
                    f"{joint_name}"
                )

            self._gravity_qpos_adrs.append(
                int(
                    self._gravity_model
                    .jnt_qposadr[
                        joint_id
                    ]
                )
            )

            self._gravity_dof_adrs.append(
                int(
                    self._gravity_model
                    .jnt_dofadr[
                        joint_id
                    ]
                )
            )

        # ====================================================
        # Finger joint mapping
        # ====================================================

        self._finger_qpos_adrs = []

        for finger_index in (
            1,
            2,
        ):
            finger_name = (
                f"{prefix}"
                f"_finger_joint"
                f"{finger_index}"
            )

            finger_id = (
                mujoco.mj_name2id(
                    self._gravity_model,
                    mujoco.mjtObj.mjOBJ_JOINT,
                    finger_name,
                )
            )

            if finger_id >= 0:
                self._finger_qpos_adrs.append(
                    int(
                        self._gravity_model
                        .jnt_qposadr[
                            finger_id
                        ]
                    )
                )

        # ====================================================
        # Gravity state
        # ====================================================

        self._gravity_active = False

        self._last_gravity_log_s = 0.0

        # ====================================================
        # Startup settle state
        # ====================================================

        self._startup_settle_active = False

        self._startup_settle_started_s = None

        self._startup_settle_prev_qpos = None

        self._startup_settle_prev_time_s = None

        self._startup_settle_stable_since_s = None

        self._startup_settle_last_log_s = 0.0

        # ====================================================
        # Real handover state
        # ====================================================

        self._handover_validation_lock = False

        self._handover_external_warned = False

        self._handover_active = False

        self._handover_complete = False

        self._handover_aborted = False

        self._handover_start_s = None

        self._handover_base_command = None

        self._handover_start_actual_qpos = None

        self._handover_target_gravity = None

        self._handover_target_ff = None

        self._handover_final_command = None

        self._handover_final_ff = None

        self._handover_prev_qpos = None

        self._handover_prev_time_s = None

        self._handover_last_log_s = 0.0

        self._handover_hold_last_log_s = 0.0

        self._handover_hold_warned = False

        print(
            "[GRAVITY] model loaded: "
            + str(
                self.gravity_model_path
            ),
            flush=True,
        )

        print(
            "[GRAVITY] mode="
            + (
                "DRY-RUN"
                if self.gravity_dry_run
                else "ACTIVE"
            )
            + " | scale="
            + f"{self.gravity_scale:.3f}"
            + " | torque_limit="
            + (
                f"{self.GRAVITY_TORQUE_LIMIT_NM:.2f}"
                " Nm"
            ),
            flush=True,
        )

        print(
            "[STARTUP SETTLE] "
            f"source={self.STARTUP_SETTLE_SOURCE}"
            " | threshold="
            f"{self.STARTUP_SETTLE_VEL_DEG_S:.2f}"
            " deg/s"
            " | hold="
            f"{self.STARTUP_SETTLE_HOLD_S:.2f}"
            " s"
            " | timeout="
            f"{self.STARTUP_SETTLE_TIMEOUT_S:.1f}"
            " s",
            flush=True,
        )

        print(
            "[HANDOVER CONFIG] "
            f"duration="
            f"{self.HANDOVER_DURATION_S:.1f} s"
            " | max_scale="
            f"{self.HANDOVER_VALIDATION_MAX_SCALE:.2f}"
            " | max_ff="
            f"{self.HANDOVER_VALIDATION_MAX_FF_NM:.2f}"
            " Nm"
            " | max_shift="
            f"{self.HANDOVER_MAX_COMMAND_SHIFT_DEG:.2f}"
            " deg",
            flush=True,
        )


    def _arm_startup_settle(self):
        now = time.monotonic()

        self._handover_validation_lock = True

        self._startup_settle_active = True

        self._startup_settle_started_s = now

        self._startup_settle_prev_qpos = None

        self._startup_settle_prev_time_s = None

        self._startup_settle_stable_since_s = None

        self._startup_settle_last_log_s = now

        # 本轮真实 handover 通过专用 dispatch 发送。
        # 普通 gravity send_position 路径暂时关闭。
        self._gravity_active = False

        print(
            "[STARTUP SETTLE] ARMED | "
            "waiting for fresh qpos samples",
            flush=True,
        )

        print(
            "[HANDOVER] VALIDATION LOCK active | "
            "external motion commands disabled",
            flush=True,
        )

        print(
            "[HANDOVER] gravity FF remains ZERO "
            "until SETTLED",
            flush=True,
        )


    def _observe_gravity(self, qpos, *, refresh, source_monotonic_s=None, send_hold=True):
        qpos = np.asarray(
            qpos,
            dtype=np.float64,
        ).reshape(-1)

        # ====================================================
        # Dynamic Gravity V2 fresh-feedback watchdog source
        #
        # This timestamp is updated ONLY on the normal
        # refresh=True qpos path.
        #
        # send_position runs faster than qpos feedback, so
        # Dynamic Gravity must not treat every send cycle as
        # a new physical state sample.
        # ====================================================

        if (
            refresh
            and qpos.shape[0] >= 7
            and np.all(
                np.isfinite(
                    qpos[:7]
                )
            )
        ):

            self._dynamic_feedback_qpos = (
                qpos.copy()
            )

            self._dynamic_feedback_time_s = (
                time.monotonic() if source_monotonic_s is None else source_monotonic_s
            )

            self._dynamic_feedback_seq = (
                int(
                    getattr(
                        self,
                        "_dynamic_feedback_seq",
                        0,
                    )
                )
                + 1
            )

        handover_was_active = (
            self._handover_active
        )

        self._update_startup_settle(qpos, source_monotonic_s)

        # 如果这一帧刚好 SETTLED：
        # _begin_real_handover() 会自己发送 alpha=0。
        #
        # 第一帧非零 alpha 从下一次 fresh qpos 开始。
        if (
            handover_was_active
            and self._handover_active
        ):
            self._update_real_handover(qpos, source_monotonic_s)

        elif send_hold and self._handover_complete:
            self._hold_real_handover(
                qpos
            )

        return qpos


    def _startup_speed_deg_s(self, qpos, dt_s):
        delta = qpos[:7] - self._startup_settle_prev_qpos[:7]
        return float(np.max(np.abs(np.rad2deg(delta / dt_s))))

    def _update_startup_settle(
        self,
        qpos,
        source_monotonic_s=None,
    ):
        """
        用 fresh qpos 差分估计 J1-J7 速度：

            velocity ~= (q_now - q_prev) / dt
        """

        if not self._startup_settle_active:
            return

        if (
            qpos.shape[0] < 7
            or not np.all(
                np.isfinite(
                    qpos[:7]
                )
            )
        ):
            return

        now = time.monotonic() if source_monotonic_s is None else source_monotonic_s

        # ====================================================
        # Timeout
        # ====================================================

        if (
            self._startup_settle_started_s
            is not None
        ):

            elapsed_total = (
                now
                - self._startup_settle_started_s
            )

            if (
                elapsed_total
                >= self.STARTUP_SETTLE_TIMEOUT_S
            ):

                self._startup_settle_active = False

                print(
                    "[STARTUP SETTLE] TIMEOUT | "
                    "real handover skipped",
                    flush=True,
                )

                return

        # ====================================================
        # First fresh sample
        # ====================================================

        if (
            self._startup_settle_prev_qpos
            is None
            or self._startup_settle_prev_time_s
            is None
        ):

            self._startup_settle_prev_qpos = (
                qpos.copy()
            )

            self._startup_settle_prev_time_s = (
                now
            )

            print(
                "[STARTUP SETTLE] "
                "first fresh qpos sample",
                flush=True,
            )

            return

        # ====================================================
        # Fresh-sample velocity estimate
        # ====================================================

        dt_s = (
            now
            - self._startup_settle_prev_time_s
        )

        if dt_s <= 1e-6:
            return

        max_vel_deg_s = self._startup_speed_deg_s(qpos, dt_s)

        self._startup_settle_prev_qpos = (
            qpos.copy()
        )

        self._startup_settle_prev_time_s = (
            now
        )

        # ====================================================
        # Stable / unstable
        # ====================================================

        if (
            max_vel_deg_s
            <= self.STARTUP_SETTLE_VEL_DEG_S
        ):

            if (
                self._startup_settle_stable_since_s
                is None
            ):

                self._startup_settle_stable_since_s = (
                    now
                )

            stable_for_s = (
                now
                - self._startup_settle_stable_since_s
            )

        else:

            self._startup_settle_stable_since_s = (
                None
            )

            stable_for_s = 0.0

        # ====================================================
        # Log
        # ====================================================

        if (
            now
            - self._startup_settle_last_log_s
            >= 0.5
        ):

            print(
                "[STARTUP SETTLE] "
                f"dt={dt_s:.3f} s"
                " | max_est_vel="
                f"{max_vel_deg_s:.3f}"
                " deg/s"
                " | stable_for="
                f"{stable_for_s:.2f} s",
                flush=True,
            )

            self._startup_settle_last_log_s = (
                now
            )

        # ====================================================
        # SETTLED -> real handover
        # ====================================================

        if (
            stable_for_s
            >= self.STARTUP_SETTLE_HOLD_S
        ):

            self._startup_settle_active = False

            print(
                "[STARTUP SETTLE] SETTLED | "
                f"max_est_vel="
                f"{max_vel_deg_s:.3f}"
                " deg/s"
                " | stable_for="
                f"{stable_for_s:.2f} s",
                flush=True,
            )

            self._begin_real_handover(
                actual_qpos=qpos,
                source_monotonic_s=source_monotonic_s,
            )


    def _handover_target(self, base_command, kps, target_ff):
        max_ff = float(np.max(np.abs(target_ff[:7])))
        if max_ff > self.HANDOVER_VALIDATION_MAX_FF_NM:
            raise ValueError(f"FF exceeds validation limit: {max_ff:.3f} Nm")
        invalid_kps = np.flatnonzero(np.abs(kps[:7]) <= 1e-9)
        if invalid_kps.size:
            raise ValueError(f"Kp invalid on J{invalid_kps[0] + 1}")

        final_command = base_command.copy()
        final_command[:7] = base_command[:7] - target_ff[:7] / kps[:7]
        shift_deg = np.rad2deg(final_command[:7] - base_command[:7])
        max_shift_deg = float(np.max(np.abs(shift_deg)))
        if max_shift_deg > self.HANDOVER_MAX_COMMAND_SHIFT_DEG:
            raise ValueError(f"planned command shift too large: {max_shift_deg:.3f} deg")
        return final_command, shift_deg


    def _begin_real_handover(
        self,
        actual_qpos,
        source_monotonic_s=None,
    ):
        """
        SETTLED 后冻结：

        q_base
        gravity
        target_ff

        然后执行：

            q_cmd(alpha)
                =
            q_base
            -
            alpha * target_ff / Kp

            tau(alpha)
                =
            alpha * target_ff
        """

        if self.gravity_dry_run:

            self._abort_real_handover(
                "gravity_dry_run is enabled"
            )

            return

        if (
            self.gravity_scale
            > self.HANDOVER_VALIDATION_MAX_SCALE
        ):

            self._abort_real_handover(
                "gravity scale too high "
                "for first validation: "
                f"{self.gravity_scale:.3f}"
            )

            return

        actual_qpos = np.asarray(
            actual_qpos,
            dtype=np.float64,
        ).reshape(-1)

        base_command = np.asarray(
            self.last_command,
            dtype=np.float64,
        ).reshape(-1)

        kps = np.asarray(
            self.kps,
            dtype=np.float64,
        ).reshape(-1)

        gravity, target_ff = (
            self._build_feedforward()
        )

        if (
            actual_qpos.shape[0] < 7
            or base_command.shape[0] < 7
            or kps.shape[0] < 7
            or target_ff.shape[0] < 7
        ):

            self._abort_real_handover(
                "invalid vector length"
            )

            return

        if not np.all(
            np.isfinite(
                actual_qpos[:7]
            )
        ):

            self._abort_real_handover(
                "invalid actual qpos"
            )

            return

        if not np.all(
            np.isfinite(
                target_ff[:7]
            )
        ):

            self._abort_real_handover(
                "invalid gravity FF"
            )

            return

        try:
            final_command, shift_deg = self._handover_target(base_command, kps, target_ff)
        except ValueError as exc:
            self._abort_real_handover(str(exc))
            return

        now = time.monotonic() if source_monotonic_s is None else source_monotonic_s

        self._handover_base_command = (
            base_command.copy()
        )

        self._handover_start_actual_qpos = (
            actual_qpos.copy()
        )

        self._handover_target_gravity = (
            gravity.copy()
        )

        self._handover_target_ff = (
            target_ff.copy()
        )

        self._handover_final_command = (
            final_command.copy()
        )

        self._handover_final_ff = (
            target_ff.copy()
        )

        self._handover_start_s = now

        self._handover_prev_qpos = (
            actual_qpos.copy()
        )

        self._handover_prev_time_s = (
            now
        )

        self._handover_last_log_s = 0.0

        self._handover_active = True

        self._handover_complete = False

        self._handover_aborted = False

        print(
            "[HANDOVER] BEGIN REAL "
            "65% VALIDATION",
            flush=True,
        )

        print(
            "[HANDOVER] base_deg   = ["
            + ", ".join(
                f"{v:+.2f}"
                for v in (
                    np.rad2deg(
                        base_command
                    )
                )
            )
            + "]",
            flush=True,
        )

        print(
            "[HANDOVER] actual_deg = ["
            + ", ".join(
                f"{v:+.2f}"
                for v in (
                    np.rad2deg(
                        actual_qpos
                    )
                )
            )
            + "]",
            flush=True,
        )

        print(
            "[HANDOVER] gravity    = ["
            + ", ".join(
                f"{v:+.3f}"
                for v in gravity
            )
            + "]",
            flush=True,
        )

        print(
            "[HANDOVER] target_ff  = ["
            + ", ".join(
                f"{v:+.3f}"
                for v in target_ff
            )
            + "]",
            flush=True,
        )

        print(
            "[HANDOVER] final_deg  = ["
            + ", ".join(
                f"{v:+.2f}"
                for v in (
                    np.rad2deg(
                        final_command
                    )
                )
            )
            + "]",
            flush=True,
        )

        print(
            "[HANDOVER] shift_deg  = ["
            + ", ".join(
                f"{v:+.3f}"
                for v in shift_deg
            )
            + "]",
            flush=True,
        )

        # ====================================================
        # First real command: alpha = 0
        #
        # q = q_base
        # FF = 0
        #
        # 与 startup 最后的 holding command 连续。
        # ====================================================

        zero_ff = np.zeros(
            7,
            dtype=np.float64,
        )

        if not self._dispatch_real_handover(
            base_command,
            zero_ff,
        ):

            self._abort_real_handover(
                "alpha=0 dispatch rejected"
            )

            return

        print(
            "[HANDOVER] alpha=0.000 "
            "dispatched | q=q_base | FF=0",
            flush=True,
        )


    def _handover_velocity_deg_s(self, previous_qpos, actual_qpos, dt_s):
        if dt_s <= 1e-6:
            return None
        return np.rad2deg((actual_qpos[:7] - previous_qpos[:7]) / dt_s)

    def _update_real_handover(
        self,
        actual_qpos,
        source_monotonic_s=None,
    ):
        """
        每个 fresh qpos 样本推进一次 handover。
        """

        if not self._handover_active:
            return

        actual_qpos = np.asarray(
            actual_qpos,
            dtype=np.float64,
        ).reshape(-1)

        if (
            actual_qpos.shape[0] < 7
            or not np.all(
                np.isfinite(
                    actual_qpos[:7]
                )
            )
        ):

            self._abort_real_handover(
                "invalid actual qpos "
                "during ramp"
            )

            return

        now = time.monotonic() if source_monotonic_s is None else source_monotonic_s

        dt_s = (
            now
            - self._handover_prev_time_s
        )

        previous_qpos = self._handover_prev_qpos
        est_vel_deg_s = self._handover_velocity_deg_s(previous_qpos, actual_qpos, dt_s)
        if est_vel_deg_s is None:
            return
        fastest_axis = int(np.argmax(np.abs(est_vel_deg_s)))
        max_vel_deg_s = float(abs(est_vel_deg_s[fastest_axis]))

        displacement_deg = (
            np.rad2deg(
                actual_qpos[:7]
                - self._handover_start_actual_qpos[
                    :7
                ]
            )
        )

        max_disp_deg = float(
            np.max(
                np.abs(
                    displacement_deg
                )
            )
        )

        self._handover_prev_qpos = (
            actual_qpos.copy()
        )

        self._handover_prev_time_s = (
            now
        )

        # ====================================================
        # Safety check before next command
        # ====================================================

        limit = self.HANDOVER_MAX_EST_VEL_DEG_S
        if limit is not None and max_vel_deg_s > limit:
            self._abort_real_handover(f"unexpected velocity: {max_vel_deg_s:.3f} deg/s")

            return

        if (
            max_disp_deg
            > self.HANDOVER_MAX_DISPLACEMENT_DEG
        ):

            self._abort_real_handover(
                "unexpected displacement: "
                f"{max_disp_deg:.3f}"
                " deg"
            )

            return

        elapsed_s = (
            now
            - self._handover_start_s
        )

        u = float(
            np.clip(
                elapsed_s
                / self.HANDOVER_DURATION_S,
                0.0,
                1.0,
            )
        )

        # Cubic smoothstep:
        #
        # alpha'(0) = 0
        # alpha'(1) = 0

        alpha = (
            u
            * u
            * (
                3.0
                - 2.0 * u
            )
        )

        kps = np.asarray(
            self.kps,
            dtype=np.float64,
        ).reshape(-1)

        target_pos = (
            self._handover_base_command.copy()
        )

        for i in range(
            7
        ):

            target_pos[i] = (
                self._handover_base_command[i]
                - alpha
                * self._handover_target_ff[i]
                / kps[i]
            )

        current_ff = (
            alpha
            * self._handover_target_ff
        )

        if not self._dispatch_real_handover(
            target_pos,
            current_ff,
        ):

            self._abort_real_handover(
                "ramp command rejected"
            )

            return

        # ====================================================
        # Ramp diagnostics
        # ====================================================

        if (
            now
            - self._handover_last_log_s
            >= self.HANDOVER_LOG_INTERVAL_S
        ):

            cmd_deg = (
                np.rad2deg(
                    target_pos
                )
            )

            actual_deg = (
                np.rad2deg(
                    actual_qpos
                )
            )

            print(
                "[HANDOVER RAMP] "
                f"u={u:.3f}"
                f" | alpha={alpha:.3f}"
                f" | max_vel="
                f"{max_vel_deg_s:.3f}"
                " deg/s"
                f" | fastest_axis=J{fastest_axis + 1}"
                f" | max_disp="
                f"{max_disp_deg:.3f}"
                " deg"
                f" | J1 cmd/act="
                f"{cmd_deg[0]:+.2f}/"
                f"{actual_deg[0]:+.2f}"
                f" | J4 cmd/act="
                f"{cmd_deg[3]:+.2f}/"
                f"{actual_deg[3]:+.2f}"
                f" | J6 cmd/act="
                f"{cmd_deg[5]:+.2f}/"
                f"{actual_deg[5]:+.2f}",
                flush=True,
            )

            self._handover_last_log_s = (
                now
            )

        # ====================================================
        # COMPLETE
        # ====================================================

        if u >= 1.0:

            self._handover_active = False

            self._handover_complete = True

            self._handover_final_command = (
                target_pos.copy()
            )

            self._handover_final_ff = (
                current_ff.copy()
            )

            self._handover_hold_last_log_s = (
                now
            )

            print(
                "[HANDOVER] COMPLETE | "
                "alpha=1.000",
                flush=True,
            )

            print(
                "[HANDOVER] "
                "final_command_deg = ["
                + ", ".join(
                    f"{v:+.2f}"
                    for v in (
                        np.rad2deg(
                            target_pos
                        )
                    )
                )
                + "]",
                flush=True,
            )

            print(
                "[HANDOVER] final_ff = ["
                + ", ".join(
                    f"{v:+.3f}"
                    for v in current_ff
                )
                + "]",
                flush=True,
            )

            print(
                "[HANDOVER] HOLD active | "
                "external motion commands "
                "still locked",
                flush=True,
            )


    def _hold_real_handover(
        self,
        actual_qpos,
    ):
        """
        handover 完成后继续显式发送：

            final q_cmd
            +
            final FF
        """

        if not self._handover_complete:
            return

        # Once the post-handover motion bridge has
        # successfully taken control, the old stationary
        # handover HOLD must stop dispatching commands.
        if getattr(
            self,
            "_post_motion_active",
            False,
        ):
            return

        if (
            self._handover_final_command
            is None
            or self._handover_final_ff
            is None
        ):
            return

        actual_qpos = np.asarray(
            actual_qpos,
            dtype=np.float64,
        ).reshape(-1)

        if (
            actual_qpos.shape[0] < 7
            or not np.all(
                np.isfinite(
                    actual_qpos[:7]
                )
            )
        ):

            self._abort_real_handover(
                "invalid qpos during HOLD"
            )

            return

        if not self._dispatch_real_handover(
            self._handover_final_command,
            self._handover_final_ff,
        ):

            self._abort_real_handover(
                "HOLD dispatch rejected"
            )

            return

        now = time.monotonic()

        if (
            now
            - self._handover_hold_last_log_s
            < self.HANDOVER_HOLD_LOG_INTERVAL_S
        ):
            return

        self._handover_hold_last_log_s = (
            now
        )

        cmd_deg = (
            np.rad2deg(
                self._handover_final_command[
                    :7
                ]
            )
        )

        actual_deg = (
            np.rad2deg(
                actual_qpos[:7]
            )
        )

        error_deg = (
            cmd_deg
            - actual_deg
        )

        start_actual_deg = (
            np.rad2deg(
                self._handover_start_actual_qpos[
                    :7
                ]
            )
        )

        displacement_deg = (
            actual_deg
            - start_actual_deg
        )

        max_disp_deg = float(
            np.max(
                np.abs(
                    displacement_deg
                )
            )
        )

        print(
            "[HANDOVER HOLD] "
            f"max_disp="
            f"{max_disp_deg:.3f}"
            " deg"
            " | J1 cmd/act/err="
            f"{cmd_deg[0]:+.2f}/"
            f"{actual_deg[0]:+.2f}/"
            f"{error_deg[0]:+.2f}"
            " | J4="
            f"{cmd_deg[3]:+.2f}/"
            f"{actual_deg[3]:+.2f}/"
            f"{error_deg[3]:+.2f}"
            " | J6="
            f"{cmd_deg[5]:+.2f}/"
            f"{actual_deg[5]:+.2f}/"
            f"{error_deg[5]:+.2f}",
            flush=True,
        )

        if (
            max_disp_deg
            > self.HANDOVER_MAX_DISPLACEMENT_DEG
            and not self._handover_hold_warned
        ):

            self._handover_hold_warned = True

            print(
                "[HANDOVER HOLD] "
                "SAFETY WARNING | "
                "displacement exceeded "
                "validation limit | "
                "Ctrl+C this run",
                flush=True,
            )


    def _abort_real_handover(
        self,
        reason,
    ):
        """
        ABORT 时：

        - 不跳回 q_base；
        - 不突然撤掉已经施加的部分 FF；
        - 锁住外部运动命令；
        - 本轮要求 Ctrl+C。
        """

        if self._handover_aborted:
            return

        self._startup_settle_active = False

        self._handover_active = False

        self._handover_complete = False

        self._handover_aborted = True

        self._gravity_active = False

        self._handover_validation_lock = True

        print(
            "[HANDOVER] ABORTED | "
            + str(
                reason
            ),
            flush=True,
        )

        print(
            "[HANDOVER] "
            "do not press motion keys | "
            "Ctrl+C this run",
            flush=True,
        )


    def _compute_gravity_torque(
        self,
    ):
        """
        根据 latest_state qpos 计算静态 MuJoCo gravity/bias torque。

        MuJoCo qvel 显式置零。
        """

        if self.latest_state is None:
            return np.zeros(7, dtype=np.float64)
        return self._gravity_at_pose(self.latest_state["qpos"], self._gravity_data)

    def _gravity_at_pose(self, qpos, data):
        gravity = np.zeros(7, dtype=np.float64)
        qpos = np.asarray(qpos, dtype=np.float64).reshape(-1)
        if qpos.shape[0] < 7:
            return gravity

        if not np.all(
            np.isfinite(
                qpos[:7]
            )
        ):
            return gravity

        data.qpos[:] = 0.0

        data.qvel[:] = 0.0

        for i in range(
            7
        ):

            data.qpos[
                self._gravity_qpos_adrs[
                    i
                ]
            ] = qpos[i]

        # 用真实 gripper coordinate
        # 近似 MuJoCo 两个 finger coordinate。

        if (
            qpos.shape[0] >= 8
            and np.isfinite(
                qpos[7]
            )
        ):

            for qpos_adr in (
                self._finger_qpos_adrs
            ):

                data.qpos[
                    qpos_adr
                ] = qpos[7]

        mujoco.mj_forward(
            self._gravity_model,
            data,
        )

        for i in range(
            7
        ):

            gravity[i] = (
                data.qfrc_bias[
                    self._gravity_dof_adrs[
                        i
                    ]
                ]
            )

        if not np.all(
            np.isfinite(
                gravity
            )
        ):

            print(
                "[GRAVITY] "
                "invalid gravity vector "
                "-> using zeros",
                flush=True,
            )

            gravity[:] = 0.0

        return gravity


    def _build_feedforward(
        self,
    ):

        gravity = (
            self._compute_gravity_torque()
        )

        return gravity, self._scaled_gravity(gravity)

    def _scaled_gravity(self, gravity):
        return np.clip(self.gravity_scale * gravity,
                       -self.GRAVITY_TORQUE_LIMIT_NM, self.GRAVITY_TORQUE_LIMIT_NM)


    def _maybe_print_gravity(
        self,
        gravity,
        torque_ff,
    ):

        now = time.monotonic()

        if (
            now
            - self._last_gravity_log_s
            < 1.0
        ):
            return

        self._last_gravity_log_s = (
            now
        )

        mode = (
            "DRY"
            if self.gravity_dry_run
            else "ACTIVE"
        )

        print(
            f"[GRAVITY {mode}] "
            "gravity = ["
            + ", ".join(
                f"{v:+.3f}"
                for v in gravity
            )
            + "]",
            flush=True,
        )

        print(
            f"[GRAVITY {mode}] "
            "ff      = ["
            + ", ".join(
                f"{v:+.3f}"
                for v in torque_ff
            )
            + "]",
            flush=True,
        )


    def _send_post_handover_position(self, position, *, overlay_step_limits=None):
        if self._handover_validation_lock:

            post_motion_active = bool(
                getattr(
                    self,
                    "_post_motion_active",
                    False,
                )
            )

            # ------------------------------------------------
            # ABORTED:
            # permanently reject external motion for this run
            # ------------------------------------------------

            if self._handover_aborted:

                if not self._handover_external_warned:

                    print(
                        "[POST-HANDOVER] "
                        "external command ignored: "
                        "handover was ABORTED",
                        flush=True,
                    )

                    self._handover_external_warned = True

                return False

            # ------------------------------------------------
            # SETTLING / RAMP:
            # external motion remains locked until COMPLETE
            # ------------------------------------------------

            if (
                not post_motion_active
                and not self._handover_complete
            ):

                if not self._handover_external_warned:

                    state_text = (
                        "RAMP"
                        if self._handover_active
                        else "SETTLING"
                    )

                    print(
                        "[HANDOVER] "
                        "external position command "
                        "ignored during "
                        + state_text,
                        flush=True,
                    )

                    self._handover_external_warned = True

                return False

            # ------------------------------------------------
            # External desired PHYSICAL position
            # ------------------------------------------------

            desired_position = np.asarray(
                position,
                dtype=np.float64,
            ).reshape(-1)

            required_position_count = (
                8
                if self.gripper_posforce
                else self.num_mit_motors
            )

            if (
                desired_position.shape[0]
                < required_position_count
                or not np.all(
                    np.isfinite(
                        desired_position[
                            :required_position_count
                        ]
                    )
                )
            ):

                print(
                    "[POST-HANDOVER] "
                    "invalid desired position rejected | "
                    f"received={desired_position.shape[0]} | "
                    f"required={required_position_count}",
                    flush=True,
                )

                return False

            # ------------------------------------------------
            # Motion reference
            #
            # FIRST external command:
            #
            #   prepare references locally
            #   but DO NOT commit bridge state yet.
            #
            # The old handover HOLD remains valid until the
            # first mapped command is successfully dispatched.
            #
            # Later commands:
            #   reuse the committed bridge reference.
            # ------------------------------------------------

            if not post_motion_active:

                latest_state = getattr(
                    self,
                    "latest_state",
                    None,
                )

                if (
                    not isinstance(
                        latest_state,
                        dict,
                    )
                    or "qpos" not in latest_state
                ):

                    print(
                        "[POST-HANDOVER] "
                        "cannot arm motion bridge: "
                        "latest qpos unavailable",
                        flush=True,
                    )

                    return False

                ref_actual = np.asarray(
                    latest_state["qpos"],
                    dtype=np.float64,
                ).reshape(-1)

                ref_command = np.asarray(
                    self.last_command,
                    dtype=np.float64,
                ).reshape(-1)

                if self._handover_final_ff is None:

                    print(
                        "[POST-HANDOVER] "
                        "cannot arm motion bridge: "
                        "final FF unavailable",
                        flush=True,
                    )

                    return False

                ref_ff = np.asarray(
                    self._handover_final_ff,
                    dtype=np.float64,
                ).reshape(-1)

            else:

                ref_actual = np.asarray(
                    self._post_motion_ref_actual,
                    dtype=np.float64,
                ).reshape(-1)

                ref_command = np.asarray(
                    self._post_motion_ref_command,
                    dtype=np.float64,
                ).reshape(-1)

                ref_ff = np.asarray(
                    self._post_motion_ff,
                    dtype=np.float64,
                ).reshape(-1)

            # ------------------------------------------------
            # Validate references
            # ------------------------------------------------

            if (
                ref_actual.shape[0]
                < self.num_mit_motors
                or ref_command.shape[0]
                < self.num_mit_motors
                or ref_ff.shape[0] < 7
                or not np.all(
                    np.isfinite(
                        ref_actual[
                            :self.num_mit_motors
                        ]
                    )
                )
                or not np.all(
                    np.isfinite(
                        ref_command[
                            :self.num_mit_motors
                        ]
                    )
                )
                or not np.all(
                    np.isfinite(
                        ref_ff[:7]
                    )
                )
            ):

                print(
                    "[POST-HANDOVER] "
                    "invalid motion reference",
                    flush=True,
                )

                return False

            # ------------------------------------------------
            # Physical desired position -> motor command
            #
            # delta:
            #
            #   q_des - q_ref_actual
            #
            # mapped:
            #
            #   q_ref_command + delta
            #
            # This preserves the gravity-supported PD bias.
            # ------------------------------------------------

            delta = (
                desired_position
                - ref_actual
            )

            delta_deg = np.rad2deg(
                delta[:7]
            )

            max_delta_deg = float(
                np.max(
                    np.abs(
                        delta_deg
                    )
                )
            )

            # ------------------------------------------------
            # Per-joint HARD post-handover validation envelope
            #
            # Slightly wider than the smoother soft workspace
            # so normal floating-point / state timing mismatch
            # does not cause a false rejection.
            #
            # Smoother:
            #   J1  [-15.0, +30.0]
            #   J2  [ -8.0, +15.0]
            #   J3  [-15.0, +15.0]
            #   J4  [-60.0, +15.0]
            #   J5  [-15.0, +15.0]
            #   J6  [-25.0, +25.0]
            #   J7  [-25.0, +25.0]
            #
            # Driver hard validation:
            #   add 0.5 deg margin.
            # ------------------------------------------------

            hard_lower_deg = np.array(
                [
                    -15.5,   # J1
                     -8.5,   # J2
                    -15.5,   # J3
                    -60.5,   # J4
                    -15.5,   # J5
                    -25.5,   # J6
                    -25.5,   # J7
                ],
                dtype=np.float64,
            )

            hard_upper_deg = np.array(
                [
                    +30.5,   # J1
                    +15.5,   # J2
                    +15.5,   # J3
                    +15.5,   # J4
                    +15.5,   # J5
                    +25.5,   # J6
                    +25.5,   # J7
                ],
                dtype=np.float64,
            )

            if self._gravity_arm_side == "left_arm":
                # J1 and J2 are the asymmetric desktop intervals whose sign
                # is mirrored on the left. J4 flexion retains its sign.
                hard_lower_deg[:2], hard_upper_deg[:2] = -hard_upper_deg[:2], -hard_lower_deg[:2]

            violated = (
                (delta_deg < hard_lower_deg)
                |
                (delta_deg > hard_upper_deg)
            )

            if np.any(
                violated
            ):

                violated_indices = np.where(
                    violated
                )[0]

                for joint_index in violated_indices:

                    print(
                        "[POST-HANDOVER] "
                        "command rejected | "
                        f"J{joint_index + 1} "
                        f"desired_offset="
                        f"{delta_deg[joint_index]:+.3f} deg "
                        f"outside hard limit "
                        f"["
                        f"{hard_lower_deg[joint_index]:+.3f}, "
                        f"{hard_upper_deg[joint_index]:+.3f}"
                        f"] deg",
                        flush=True,
                    )

                # Important:
                #
                # Do not commit bridge state after an invalid
                # command. The previous valid command remains
                # active safely.

                return False

            mapped_position = (
                ref_command.copy()
            )

            # ------------------------------------------------
            # J1-J7:
            #   physical desired position -> gravity-supported
            #   motor command.
            #
            # J8:
            #   gripper is POS_FORCE controlled and must NOT
            #   pass through the gravity bridge.
            # ------------------------------------------------

            n = min(
                7,
                mapped_position.shape[0],
                desired_position.shape[0],
                ref_actual.shape[0],
            )

            mapped_position[:n] = (
                ref_command[:n]
                + delta[:n]
            )

            if desired_position.shape[0] > 7:

                mapped_position[7] = (
                    desired_position[7]
                )

            # ------------------------------------------------
            # DELTA-ANCHORED DYNAMIC GRAVITY V2
            #
            # Architecture:
            #
            #   validated frozen bridge
            #            +
            #   MuJoCo gravity CHANGE from reference
            #
            # V2 keeps the validated delta-anchored structure
            # from V1, but removes the discontinuous:
            #
            #       guard exceeded -> frozen FALLBACK
            #
            # Instead:
            #
            #   1. FF delta is continuously clipped
            #      relative to the validated reference FF.
            #
            #   2. FF uses a slew-rate limiter.
            #
            #   3. Position correction is continuously clipped.
            #
            #   4. Position correction also uses a slew limiter.
            #
            #   5. Dynamic updates require fresh real qpos.
            #
            # If feedback becomes stale or an invalid model
            # result appears, the LAST VALID small dynamic
            # overlay is held instead of jumping back to zero.
            #
            # J1-J7 only.
            # J8 remains on the independent POS_FORCE path.
            # ------------------------------------------------

            frozen_position = (
                mapped_position.copy()
            )

            dispatch_ff = (
                ref_ff.copy()
            )

            dynamic_now_s = (
                time.monotonic()
            )

            dynamic_last_log_s = getattr(
                self,
                "_dynamic_gravity_last_log_s",
                0.0,
            )

            dynamic_log_due = (
                dynamic_now_s
                - dynamic_last_log_s
                >= 0.50
            )

            # =================================================
            # V2 safety constants
            # =================================================

            DYN_FF_ABS_LIMIT_NM = 2.95

            # Maximum dynamic FF CHANGE relative to the
            # already validated startup reference.
            DYN_FF_DELTA_LIMIT_NM = 0.25

            # Maximum rate at which the actual dispatched
            # dynamic FF may change.
            DYN_FF_SLEW_NM_S = 0.50

            # Maximum dynamic position correction relative
            # to the frozen bridge.
            DYN_POS_CORR_LIMIT_DEG = 0.10

            # Maximum rate at which dynamic position
            # correction may change.
            DYN_POS_CORR_SLEW_DEG_S = self.POSITION_CORRECTION_SLEW_DEG_S

            # qpos feedback older than this is not used to
            # compute a new gravity overlay.
            DYN_FEEDBACK_MAX_AGE_S = 0.30

            # =================================================
            # Previous valid V2 overlay.
            #
            # Defaults are exactly the validated frozen bridge:
            #
            #   FF = ref_ff
            #   position correction = 0
            #
            # Therefore first activation is bumpless.
            # =================================================

            previous_dynamic_ff = np.asarray(
                getattr(
                    self,
                    "_dynamic_v2_applied_ff",
                    ref_ff[:7],
                ),
                dtype=np.float64,
            ).reshape(-1)

            if (
                previous_dynamic_ff.shape[0] < 7
                or not np.all(
                    np.isfinite(
                        previous_dynamic_ff[:7]
                    )
                )
            ):

                previous_dynamic_ff = (
                    ref_ff[:7].copy()
                )

            else:

                previous_dynamic_ff = (
                    previous_dynamic_ff[:7].copy()
                )

            previous_correction_rad = np.asarray(
                getattr(
                    self,
                    "_dynamic_v2_applied_correction_rad",
                    np.zeros(
                        7,
                        dtype=np.float64,
                    ),
                ),
                dtype=np.float64,
            ).reshape(-1)

            if (
                previous_correction_rad.shape[0] < 7
                or not np.all(
                    np.isfinite(
                        previous_correction_rad[:7]
                    )
                )
            ):

                previous_correction_rad = np.zeros(
                    7,
                    dtype=np.float64,
                )

            else:

                previous_correction_rad = (
                    previous_correction_rad[:7].copy()
                )

            # -------------------------------------------------
            # Always begin from LAST VALID overlay.
            #
            # This is important:
            #
            # stale/invalid input must NOT cause a discontinuous
            # jump back to the frozen bridge.
            # -------------------------------------------------

            mapped_position[:7] = (
                frozen_position[:7]
                + previous_correction_rad
            )

            dispatch_ff[:7] = (
                previous_dynamic_ff
            )

            # =================================================
            # Fresh real-feedback watchdog
            # =================================================

            feedback_time_s = getattr(
                self,
                "_dynamic_feedback_time_s",
                None,
            )

            feedback_seq = getattr(
                self,
                "_dynamic_feedback_seq",
                None,
            )

            feedback_age_s = float(
                "inf"
            )

            feedback_fresh = False

            if feedback_time_s is not None:

                try:

                    feedback_age_s = max(
                        0.0,
                        dynamic_now_s
                        - float(
                            feedback_time_s
                        ),
                    )

                    feedback_fresh = (
                        np.isfinite(
                            feedback_age_s
                        )
                        and feedback_age_s
                        <= DYN_FEEDBACK_MAX_AGE_S
                    )

                except (
                    TypeError,
                    ValueError,
                ):

                    feedback_age_s = float(
                        "inf"
                    )

                    feedback_fresh = False

            # =================================================
            # Dynamic state
            # =================================================

            dynamic_control_active = False

            dynamic_hold_reason = None

            delta_gravity = None

            delta_ff_model = None

            ff_delta_target = None

            applied_ff_delta = (
                previous_dynamic_ff
                - ref_ff[:7]
            )

            position_correction_raw_deg = None

            applied_correction_deg = (
                np.rad2deg(
                    previous_correction_rad
                )
            )

            ff_target_saturated = False

            correction_target_saturated = False

            ff_target_delta_max_nm = float(
                np.max(
                    np.abs(
                        applied_ff_delta
                    )
                )
            )

            ff_applied_delta_max_nm = (
                ff_target_delta_max_nm
            )

            correction_raw_max_deg = float(
                np.max(
                    np.abs(
                        applied_correction_deg
                    )
                )
            )

            correction_applied_max_deg = (
                correction_raw_max_deg
            )

            # =================================================
            # Dynamic update only with fresh feedback
            # =================================================

            if post_motion_active:

                last_feedback_seq_used = getattr(
                    self,
                    "_dynamic_v2_last_feedback_seq_used",
                    None,
                )

                new_feedback_sample = (
                    feedback_fresh
                    and feedback_seq is not None
                    and feedback_seq
                    != last_feedback_seq_used
                )

                if new_feedback_sample:

                    gravity_now, ff_model_now = (
                        self._build_feedforward()
                    )

                    kps_now = np.asarray(
                        self.kps,
                        dtype=np.float64,
                    ).reshape(-1)

                    dynamic_inputs_valid = (
                        gravity_now.shape[0] >= 7
                        and ff_model_now.shape[0] >= 7
                        and ref_ff.shape[0] >= 7
                        and kps_now.shape[0] >= 7
                        and np.all(
                            np.isfinite(
                                gravity_now[:7]
                            )
                        )
                        and np.all(
                            np.isfinite(
                                ff_model_now[:7]
                            )
                        )
                        and np.all(
                            np.isfinite(
                                ref_ff[:7]
                            )
                        )
                        and np.all(
                            np.isfinite(
                                kps_now[:7]
                            )
                        )
                        and np.all(
                            np.abs(
                                kps_now[:7]
                            )
                            > 1e-9
                        )
                    )

                    if dynamic_inputs_valid:

                        has_dynamic_reference = (
                            hasattr(
                                self,
                                "_dynamic_gravity_ref_gravity",
                            )
                            and hasattr(
                                self,
                                "_dynamic_gravity_ref_ff",
                            )
                        )

                        # -------------------------------------
                        # Capture model reference once.
                        #
                        # Also explicitly reset V2 overlay to
                        # the validated real bridge.
                        # -------------------------------------

                        if not has_dynamic_reference:

                            self._dynamic_gravity_ref_gravity = (
                                gravity_now.copy()
                            )

                            self._dynamic_gravity_ref_ff = (
                                ff_model_now.copy()
                            )

                            self._dynamic_v2_applied_ff = (
                                ref_ff[:7].copy()
                            )

                            self._dynamic_v2_applied_correction_rad = (
                                np.zeros(
                                    7,
                                    dtype=np.float64,
                                )
                            )

                            self._dynamic_v2_last_update_s = (
                                dynamic_now_s
                            )

                            previous_dynamic_ff = (
                                ref_ff[:7].copy()
                            )

                            previous_correction_rad = (
                                np.zeros(
                                    7,
                                    dtype=np.float64,
                                )
                            )

                            mapped_position[:7] = (
                                frozen_position[:7]
                            )

                            dispatch_ff[:7] = (
                                ref_ff[:7]
                            )

                            print(
                                "[DYN-GRAVITY V2] "
                                "REFERENCE CAPTURED",
                                flush=True,
                            )

                            print(
                                "[DYN-GRAVITY V2] "
                                "gravity_ref = ["
                                + ", ".join(
                                    f"{v:+.3f}"
                                    for v in gravity_now[:7]
                                )
                                + "]",
                                flush=True,
                            )

                            print(
                                "[DYN-GRAVITY V2] "
                                "ff_model_ref = ["
                                + ", ".join(
                                    f"{v:+.3f}"
                                    for v in ff_model_now[:7]
                                )
                                + "]",
                                flush=True,
                            )

                        gravity_ref = np.asarray(
                            self._dynamic_gravity_ref_gravity,
                            dtype=np.float64,
                        ).reshape(-1)

                        ff_model_ref = np.asarray(
                            self._dynamic_gravity_ref_ff,
                            dtype=np.float64,
                        ).reshape(-1)

                        reference_valid = (
                            gravity_ref.shape[0] >= 7
                            and ff_model_ref.shape[0] >= 7
                            and np.all(
                                np.isfinite(
                                    gravity_ref[:7]
                                )
                            )
                            and np.all(
                                np.isfinite(
                                    ff_model_ref[:7]
                                )
                            )
                        )

                        if reference_valid:

                            delta_gravity = (
                                gravity_now[:7]
                                - gravity_ref[:7]
                            )

                            delta_ff_model = (
                                ff_model_now[:7]
                                - ff_model_ref[:7]
                            )

                            # ================================
                            # 1. CONTINUOUS relative FF limit
                            # ================================

                            ff_delta_target = np.clip(
                                delta_ff_model,
                                -DYN_FF_DELTA_LIMIT_NM,
                                +DYN_FF_DELTA_LIMIT_NM,
                            )

                            ff_target_saturated = bool(
                                np.any(
                                    np.abs(
                                        delta_ff_model
                                    )
                                    >
                                    DYN_FF_DELTA_LIMIT_NM
                                    + 1e-12
                                )
                            )

                            dynamic_ff_target = (
                                ref_ff[:7]
                                + ff_delta_target
                            )

                            dynamic_ff_target_clipped = np.clip(
                                dynamic_ff_target,
                                -DYN_FF_ABS_LIMIT_NM,
                                +DYN_FF_ABS_LIMIT_NM,
                            )

                            if np.any(
                                np.abs(
                                    dynamic_ff_target_clipped
                                    - dynamic_ff_target
                                )
                                > 1e-12
                            ):

                                ff_target_saturated = True

                            dynamic_ff_target = (
                                dynamic_ff_target_clipped
                            )

                            # ================================
                            # Time step for slew limiters
                            # ================================

                            previous_update_s = float(
                                getattr(
                                    self,
                                    "_dynamic_v2_last_update_s",
                                    dynamic_now_s,
                                )
                            )

                            dynamic_dt_s = float(
                                np.clip(
                                    dynamic_now_s
                                    - previous_update_s,
                                    0.0,
                                    0.10,
                                )
                            )

                            # ================================
                            # 2. FF SLEW-RATE LIMITER
                            # ================================

                            max_ff_step_nm = (
                                DYN_FF_SLEW_NM_S
                                * dynamic_dt_s
                            )

                            ff_step_nm = np.clip(
                                dynamic_ff_target
                                - previous_dynamic_ff,
                                -max_ff_step_nm,
                                +max_ff_step_nm,
                            )

                            dynamic_ff_applied = (
                                previous_dynamic_ff
                                + ff_step_nm
                            )

                            dynamic_ff_applied = np.clip(
                                dynamic_ff_applied,
                                -DYN_FF_ABS_LIMIT_NM,
                                +DYN_FF_ABS_LIMIT_NM,
                            )

                            applied_ff_delta = (
                                dynamic_ff_applied
                                - ref_ff[:7]
                            )

                            # ================================
                            # Position correction is computed
                            # from the ACTUALLY APPLIED FF,
                            # not from the unclipped model FF.
                            # ================================

                            position_correction_raw_rad = (
                                (
                                    delta_gravity
                                    - applied_ff_delta
                                )
                                / kps_now[:7]
                            )

                            position_correction_raw_deg = (
                                np.rad2deg(
                                    position_correction_raw_rad
                                )
                            )

                            # ================================
                            # 3. CONTINUOUS position limit
                            # ================================

                            position_correction_target_deg = (
                                np.clip(
                                    position_correction_raw_deg,
                                    -DYN_POS_CORR_LIMIT_DEG,
                                    +DYN_POS_CORR_LIMIT_DEG,
                                )
                            )

                            correction_target_saturated = bool(
                                np.any(
                                    np.abs(
                                        position_correction_raw_deg
                                    )
                                    >
                                    DYN_POS_CORR_LIMIT_DEG
                                    + 1e-12
                                )
                            )

                            position_correction_target_rad = (
                                np.deg2rad(
                                    position_correction_target_deg
                                )
                            )

                            # ================================
                            # 4. POSITION-CORRECTION SLEW
                            # ================================

                            max_correction_step_rad = (
                                math.radians(
                                    DYN_POS_CORR_SLEW_DEG_S
                                    * dynamic_dt_s
                                )
                            )
                            if overlay_step_limits is not None:
                                max_correction_step_rad = min(max_correction_step_rad, overlay_step_limits[0])

                            correction_step_rad = np.clip(
                                position_correction_target_rad
                                - previous_correction_rad,
                                -max_correction_step_rad,
                                +max_correction_step_rad,
                            )

                            correction_applied_rad = (
                                previous_correction_rad
                                + correction_step_rad
                            )

                            correction_applied_deg = (
                                np.rad2deg(
                                    correction_applied_rad
                                )
                            )

                            # ================================
                            # Final finite candidate
                            # ================================

                            dynamic_candidate = (
                                frozen_position.copy()
                            )

                            dynamic_candidate[:7] = (
                                frozen_position[:7]
                                + correction_applied_rad
                            )

                            candidate_valid = (
                                np.all(
                                    np.isfinite(
                                        dynamic_candidate[:7]
                                    )
                                )
                                and np.all(
                                    np.isfinite(
                                        dynamic_ff_applied
                                    )
                                )
                                and np.all(
                                    np.isfinite(
                                        correction_applied_rad
                                    )
                                )
                            )

                            if candidate_valid:

                                mapped_position[:7] = (
                                    dynamic_candidate[:7]
                                )

                                dispatch_ff[:7] = (
                                    dynamic_ff_applied
                                )

                                self._dynamic_v2_applied_ff = (
                                    dynamic_ff_applied.copy()
                                )

                                self._dynamic_v2_applied_correction_rad = (
                                    correction_applied_rad.copy()
                                )

                                self._dynamic_v2_last_update_s = (
                                    dynamic_now_s
                                )
                                
                                self._dynamic_v2_last_feedback_seq_used = (
                                    feedback_seq
                                )

                                dynamic_control_active = True

                                ff_target_delta_max_nm = float(
                                    np.max(
                                        np.abs(
                                            ff_delta_target
                                        )
                                    )
                                )

                                ff_applied_delta_max_nm = float(
                                    np.max(
                                        np.abs(
                                            applied_ff_delta
                                        )
                                    )
                                )

                                correction_raw_max_deg = float(
                                    np.max(
                                        np.abs(
                                            position_correction_raw_deg
                                        )
                                    )
                                )

                                correction_applied_max_deg = float(
                                    np.max(
                                        np.abs(
                                            correction_applied_deg
                                        )
                                    )
                                )

                            else:

                                dynamic_hold_reason = (
                                    "non-finite candidate"
                                )

                        else:

                            dynamic_hold_reason = (
                                "invalid dynamic reference"
                            )

                    else:

                        dynamic_hold_reason = (
                            "invalid dynamic inputs"
                        )

                else:

                    if feedback_fresh:

                        # No NEW qpos yet.
                        #
                        # Keep the last valid dynamic overlay,
                        # but do NOT mark this cycle as a new
                        # ACTIVE dynamic update because gravity
                        # was not recomputed from a fresh sample.
                        dynamic_hold_reason = (
                            "waiting for new qpos sample"
                        )

                    else:

                        dynamic_hold_reason = (
                            "stale qpos feedback"
                        )

            # =================================================
            # V2 diagnostics
            # =================================================

            if (
                post_motion_active
                and dynamic_log_due
            ):

                self._dynamic_gravity_last_log_s = (
                    dynamic_now_s
                )

                feedback_age_text = (
                    f"{feedback_age_s:.3f}"
                    if np.isfinite(
                        feedback_age_s
                    )
                    else "inf"
                )

                print(
                    "[DYN-GRAVITY V2] "
                    f"feedback_age="
                    f"{feedback_age_text} s | "
                    f"seq={feedback_seq}",
                    flush=True,
                )

                if dynamic_control_active:

                    print(
                        "[DYN-GRAVITY V2] "
                        "delta_gravity = ["
                        + ", ".join(
                            f"{v:+.3f}"
                            for v in delta_gravity
                        )
                        + "]",
                        flush=True,
                    )

                    print(
                        "[DYN-GRAVITY V2] "
                        "dispatch_ff = ["
                        + ", ".join(
                            f"{v:+.3f}"
                            for v in dispatch_ff[:7]
                        )
                        + "]",
                        flush=True,
                    )

                    print(
                        "[DYN-GRAVITY V2] "
                        "position_correction_deg = ["
                        + ", ".join(
                            f"{v:+.3f}"
                            for v in (
                                np.rad2deg(
                                    mapped_position[:7]
                                    - frozen_position[:7]
                                )
                            )
                        )
                        + "]",
                        flush=True,
                    )

                    saturation_text = []

                    if ff_target_saturated:

                        saturation_text.append(
                            "FF"
                        )

                    if correction_target_saturated:

                        saturation_text.append(
                            "POS"
                        )

                    if saturation_text:

                        saturation_status = (
                            "SATURATED("
                            + ",".join(
                                saturation_text
                            )
                            + ")"
                        )

                    else:

                        saturation_status = (
                            "UNSATURATED"
                        )

                    print(
                        "[DYN-GRAVITY V2] "
                        "ACTIVE | "
                        f"ff_target_delta="
                        f"{ff_target_delta_max_nm:.3f} Nm | "
                        f"ff_applied_delta="
                        f"{ff_applied_delta_max_nm:.3f} Nm | "
                        f"corr_raw="
                        f"{correction_raw_max_deg:.3f} deg | "
                        f"corr_applied="
                        f"{correction_applied_max_deg:.3f} deg | "
                        f"{saturation_status}",
                        flush=True,
                    )

                else:

                    held_ff_delta_max_nm = float(
                        np.max(
                            np.abs(
                                dispatch_ff[:7]
                                - ref_ff[:7]
                            )
                        )
                    )

                    held_correction_max_deg = float(
                        np.max(
                            np.abs(
                                np.rad2deg(
                                    mapped_position[:7]
                                    - frozen_position[:7]
                                )
                            )
                        )
                    )

                    print(
                        "[DYN-GRAVITY V2] "
                        "HOLD LAST VALID OVERLAY | "
                        f"reason={dynamic_hold_reason} | "
                        f"held_ff_delta="
                        f"{held_ff_delta_max_nm:.3f} Nm | "
                        f"held_correction="
                        f"{held_correction_max_deg:.3f} deg",
                        flush=True,
                    )

            # ------------------------------------------------

            # ------------------------------------------------
            # J4 SLOW TRIM V3
            #
            # Segment-local steady-state correction.
            #
            # Key difference from V2:
            #
            #   A trim learned at one J4 target must NOT be
            #   carried indefinitely into another target.
            #
            # During a new motion segment:
            #   existing trim is released smoothly toward ZERO.
            #
            # At the new HOLD:
            #   only a small LOCAL residual error may be trimmed.
            #
            # Safety:
            #   - J4 only
            #   - smooth trim release during motion
            #   - target stable >= 1.00 s
            #   - actual J4 position quiet >= 0.75 s
            #   - quiet movement threshold = 0.03 deg
            #   - adapt only:
            #         0.10 deg < |error| <= 0.30 deg
            #   - one step <= 0.02 deg
            #   - after every step, re-wait for quiet
            #   - local trim limited to +/-0.20 deg
            # ------------------------------------------------

            if (
                post_motion_active
                and n > 3
            ):

                trim_now_s = time.monotonic()

                desired_j4 = float(
                    desired_position[3]
                )

                # --------------------------------------------
                # Lazy initialization
                # --------------------------------------------

                if not hasattr(
                    self,
                    "_post_motion_j4_trim_rad",
                ):

                    self._post_motion_j4_trim_rad = 0.0

                    self._post_motion_j4_last_desired_rad = (
                        desired_j4
                    )

                    self._post_motion_j4_target_stable_since_s = (
                        trim_now_s
                    )

                    self._post_motion_j4_last_cycle_s = (
                        trim_now_s
                    )

                    self._post_motion_j4_last_update_s = (
                        trim_now_s
                    )

                    self._post_motion_j4_quiet_anchor_rad = None

                    self._post_motion_j4_quiet_since_s = None

                    self._post_motion_j4_error_warned = False

                    print(
                        "[J4 TRIM V3] initialized | "
                        "segment-local | "
                        "release=0.50 deg/s | "
                        "target_stable>=1.00 s | "
                        "actual_quiet>=0.75 s | "
                        "deadband=0.10 deg | "
                        "adapt_error<=0.30 deg | "
                        "step<=0.02 deg | "
                        "local_limit=+/-0.20 deg",
                        flush=True,
                    )

                trim_rad = float(
                    self._post_motion_j4_trim_rad
                )

                last_desired_j4 = float(
                    self._post_motion_j4_last_desired_rad
                )

                last_cycle_s = float(
                    self._post_motion_j4_last_cycle_s
                )

                cycle_dt_s = (
                    trim_now_s
                    - last_cycle_s
                )

                cycle_dt_s = float(
                    np.clip(
                        cycle_dt_s,
                        0.0,
                        0.10,
                    )
                )

                self._post_motion_j4_last_cycle_s = (
                    trim_now_s
                )

                # --------------------------------------------
                # Detect target motion.
                # --------------------------------------------

                target_change_tol_rad = math.radians(
                    0.005
                )

                target_changed = (
                    abs(
                        desired_j4
                        - last_desired_j4
                    )
                    > target_change_tol_rad
                )

                if target_changed:

                    self._post_motion_j4_target_stable_since_s = (
                        trim_now_s
                    )

                    self._post_motion_j4_quiet_since_s = None

                    self._post_motion_j4_quiet_anchor_rad = None

                    self._post_motion_j4_error_warned = False

                self._post_motion_j4_last_desired_rad = (
                    desired_j4
                )

                target_stable_for_s = (
                    trim_now_s
                    - self._post_motion_j4_target_stable_since_s
                )

                # --------------------------------------------
                # Smoothly release OLD segment trim.
                #
                # Do NOT reset trim instantly because that would
                # create a motor-command discontinuity.
                #
                # Release while target is moving / newly settled.
                # --------------------------------------------

                if target_stable_for_s < 1.00:

                    trim_release_rate_rad_s = (
                        math.radians(
                            self.J4_TRIM_RELEASE_DEG_S
                        )
                    )

                    max_release_rad = (
                        trim_release_rate_rad_s
                        * cycle_dt_s
                    )
                    if overlay_step_limits is not None:
                        max_release_rad = min(max_release_rad, overlay_step_limits[1])

                    if abs(trim_rad) <= max_release_rad:

                        trim_rad = 0.0

                    elif trim_rad > 0.0:

                        trim_rad -= max_release_rad

                    else:

                        trim_rad += max_release_rad

                    self._post_motion_j4_trim_rad = (
                        trim_rad
                    )

                # --------------------------------------------
                # Actual J4 state.
                # --------------------------------------------

                latest_state = getattr(
                    self,
                    "latest_state",
                    None,
                )

                if (
                    isinstance(
                        latest_state,
                        dict,
                    )
                    and "qpos" in latest_state
                ):

                    actual_trim_qpos = np.asarray(
                        latest_state["qpos"],
                        dtype=np.float64,
                    ).reshape(-1)

                    if (
                        actual_trim_qpos.shape[0] > 3
                        and np.isfinite(
                            actual_trim_qpos[3]
                        )
                    ):

                        actual_j4 = float(
                            actual_trim_qpos[3]
                        )

                        # ------------------------------------
                        # REAL position quiet detector.
                        #
                        # Do not derive velocity from every
                        # send_position call because several
                        # calls may observe the same qpos sample.
                        #
                        # Instead:
                        #   if actual position moves >= 0.03 deg
                        #   from the quiet anchor, restart timer.
                        # ------------------------------------

                        quiet_motion_threshold_rad = (
                            math.radians(
                                0.03
                            )
                        )

                        quiet_anchor_rad = getattr(
                            self,
                            "_post_motion_j4_quiet_anchor_rad",
                            None,
                        )

                        quiet_since_s = getattr(
                            self,
                            "_post_motion_j4_quiet_since_s",
                            None,
                        )

                        if quiet_anchor_rad is None:

                            self._post_motion_j4_quiet_anchor_rad = (
                                actual_j4
                            )

                            self._post_motion_j4_quiet_since_s = (
                                trim_now_s
                            )

                            quiet_since_s = trim_now_s

                        elif (
                            abs(
                                actual_j4
                                - quiet_anchor_rad
                            )
                            >= quiet_motion_threshold_rad
                        ):

                            self._post_motion_j4_quiet_anchor_rad = (
                                actual_j4
                            )

                            self._post_motion_j4_quiet_since_s = (
                                trim_now_s
                            )

                            quiet_since_s = trim_now_s

                        if quiet_since_s is None:

                            quiet_for_s = 0.0

                        else:

                            quiet_for_s = (
                                trim_now_s
                                - quiet_since_s
                            )

                        # ------------------------------------
                        # Physical tracking error.
                        # ------------------------------------

                        physical_error_rad = (
                            desired_j4
                            - actual_j4
                        )

                        physical_error_deg = (
                            math.degrees(
                                physical_error_rad
                            )
                        )

                        deadband_rad = math.radians(
                            0.10
                        )

                        max_adapt_error_rad = math.radians(
                            0.30
                        )

                        max_step_rad = math.radians(
                            self.J4_TRIM_STEP_DEG
                        )
                        if overlay_step_limits is not None:
                            max_step_rad = min(max_step_rad, overlay_step_limits[1])

                        max_trim_rad = math.radians(
                            0.20
                        )

                        update_due = (
                            trim_now_s
                            - self._post_motion_j4_last_update_s
                            >= 0.20
                        )

                        target_is_stable = (
                            target_stable_for_s
                            >= 1.00
                        )

                        actual_is_quiet = (
                            quiet_for_s
                            >= 0.75
                        )

                        error_in_adapt_window = (
                            abs(
                                physical_error_rad
                            )
                            > deadband_rad
                            and abs(
                                physical_error_rad
                            )
                            <= max_adapt_error_rad
                        )

                        # ------------------------------------
                        # Local steady-state adaptation.
                        # ------------------------------------

                        if (
                            dynamic_control_active
                            and target_is_stable
                            and actual_is_quiet
                            and update_due
                            and error_in_adapt_window
                        ):

                            useful_error_rad = (
                                abs(
                                    physical_error_rad
                                )
                                - deadband_rad
                            )

                            trim_step_rad = min(
                                max_step_rad,
                                useful_error_rad,
                            )

                            trim_step_rad *= (
                                1.0
                                if physical_error_rad > 0.0
                                else -1.0
                            )

                            new_trim_rad = float(
                                np.clip(
                                    trim_rad
                                    + trim_step_rad,
                                    -max_trim_rad,
                                    max_trim_rad,
                                )
                            )

                            applied_step_rad = (
                                new_trim_rad
                                - trim_rad
                            )

                            trim_rad = (
                                new_trim_rad
                            )

                            self._post_motion_j4_trim_rad = (
                                trim_rad
                            )

                            self._post_motion_j4_last_update_s = (
                                trim_now_s
                            )

                            # --------------------------------
                            # After every trim step, require
                            # the REAL arm to settle again.
                            # --------------------------------

                            self._post_motion_j4_quiet_anchor_rad = (
                                actual_j4
                            )

                            self._post_motion_j4_quiet_since_s = (
                                trim_now_s
                            )

                            print(
                                "[J4 TRIM V3] "
                                f"desired="
                                f"{math.degrees(desired_j4):+.3f} deg"
                                " | actual="
                                f"{math.degrees(actual_j4):+.3f} deg"
                                " | error="
                                f"{physical_error_deg:+.3f} deg"
                                " | quiet="
                                f"{quiet_for_s:.2f} s"
                                " | step="
                                f"{math.degrees(applied_step_rad):+.3f} deg"
                                " | trim="
                                f"{math.degrees(trim_rad):+.3f} deg",
                                flush=True,
                            )

                        # ------------------------------------
                        # Large steady error:
                        # do NOT integrate it.
                        # ------------------------------------

                        elif (
                            target_is_stable
                            and actual_is_quiet
                            and abs(
                                physical_error_rad
                            )
                            > max_adapt_error_rad
                        ):

                            if not (
                                self._post_motion_j4_error_warned
                            ):

                                print(
                                    "[J4 TRIM V3] "
                                    "adaptation frozen | "
                                    "steady error too large | "
                                    f"error="
                                    f"{physical_error_deg:+.3f} deg "
                                    "> 0.300 deg",
                                    flush=True,
                                )

                                self._post_motion_j4_error_warned = (
                                    True
                                )

                        else:

                            self._post_motion_j4_error_warned = (
                                False
                            )

                # --------------------------------------------
                # Apply LOCAL trim continuously.
                #
                # During a new motion segment it is being
                # smoothly released toward zero.
                # --------------------------------------------

                mapped_position[3] += trim_rad

            # ------------------------------------------------
            # TRANSACTIONAL HANDOFF
            #
            # First dispatch happens BEFORE bridge activation.
            #
            # Failure:
            #   old handover HOLD remains active.
            #
            # Success:
            #   commit references and activate bridge.
            # ------------------------------------------------

            result = self._dispatch_real_handover(
                mapped_position,
                dispatch_ff,
            )

            if not result:

                if not post_motion_active:

                    print(
                        "[POST-HANDOVER] "
                        "first mapped command rejected | "
                        "handover HOLD remains active",
                        flush=True,
                    )

                return False
            

            # ------------------------------------------------
            # Commit bridge only AFTER successful dispatch
            # ------------------------------------------------

            if not post_motion_active:

                self._post_motion_ref_actual = (
                    ref_actual.copy()
                )

                self._post_motion_ref_command = (
                    ref_command.copy()
                )

                self._post_motion_ff = (
                    ref_ff.copy()
                )

                self._post_motion_active = True

                self._handover_external_warned = False

                print(
                    "[POST-HANDOVER] "
                    "motion bridge ARMED",
                    flush=True,
                )

                print(
                    "[POST-HANDOVER] "
                    "ref_actual_deg = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in np.rad2deg(
                            self._post_motion_ref_actual
                        )
                    )
                    + "]",
                    flush=True,
                )

                print(
                    "[POST-HANDOVER] "
                    "ref_command_deg = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in np.rad2deg(
                            self._post_motion_ref_command
                        )
                    )
                    + "]",
                    flush=True,
                )
            # ------------------------------------------------
            # Post-handover J8 gripper dispatch
            #
            # J1-J7 have already been accepted and dispatched
            # through the gravity-supported MIT path.
            #
            # J8 uses the driver's original POS_FORCE path.
            #
            # This block is reached only after the motion bridge
            # has been committed, so startup handover / HOLD
            # still leave the gripper untouched.
            # ------------------------------------------------

            if (
                self.gripper_posforce
                and desired_position.shape[0] > 7
            ):

                self._send_post_motion_gripper(desired_position)

            # ------------------------------------------------
            # First successful mapped-command diagnostic
            # ------------------------------------------------

            if not getattr(
                self,
                "_post_motion_first_log_done",
                False,
            ):

                print(
                    "[POST-HANDOVER] "
                    "first mapped command dispatched",
                    flush=True,
                )

                print(
                    "[POST-HANDOVER] "
                    "desired_deg = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in np.rad2deg(
                            desired_position
                        )
                    )
                    + "]",
                    flush=True,
                )

                print(
                    "[POST-HANDOVER] "
                    "mapped_deg  = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in np.rad2deg(
                            mapped_position
                        )
                    )
                    + "]",
                    flush=True,
                )

                self._post_motion_first_log_done = True

            return True

        return False


class GravityCompensatedDriver(GravityHandover, openarm_driver.SingleArmDriver):
    """Desktop SDK owner using the shared gravity handover and motion bridge."""

    def __init__(
        self,
        arm_side,
        config=None,
        kps=None,
        kds=None,
        safety_checker=None,
        can_interface=None,
        gravity_model=None,
        gravity_scale=0.0,
        gravity_dry_run=False,
    ):
        self._initialize_gravity(arm_side, gravity_model, gravity_scale, gravity_dry_run)
        super().__init__(
            arm_side=arm_side,
            config=config,
            kps=kps,
            kds=kds,
            safety_checker=safety_checker,
            can_interface=can_interface,
        )


    def start(self):
        """
        super().start() 内仍保持原始 zero-FF startup。

        startup 完成之后：
        - 锁住外部运动命令；
        - 开始 fresh-qpos settle 检测；
        - gravity FF 仍为 0；
        - SETTLED 后由 handover 专用路径接管。
        """

        self._gravity_active = False

        # super().start() 期间一定要保持 False。
        # base startup 可能内部调用 self.send_position()。
        self._handover_validation_lock = False

        self._handover_external_warned = False

        self._startup_settle_active = False

        self._startup_settle_started_s = None

        self._startup_settle_prev_qpos = None

        self._startup_settle_prev_time_s = None

        self._startup_settle_stable_since_s = None

        self._startup_settle_last_log_s = 0.0

        self._handover_active = False

        self._handover_complete = False

        self._handover_aborted = False

        self._handover_start_s = None

        self._handover_base_command = None

        self._handover_start_actual_qpos = None

        self._handover_target_gravity = None

        self._handover_target_ff = None

        self._handover_final_command = None

        self._handover_final_ff = None

        self._handover_prev_qpos = None

        self._handover_prev_time_s = None

        self._handover_last_log_s = 0.0

        self._handover_hold_last_log_s = 0.0

        self._handover_hold_warned = False

        result = super().start()

        if result:
            self._arm_startup_settle()
        return result

    def stop(self):
        """
        stop 前解除 validation lock，
        避免 base stop 内部命令被拦截。
        """

        self._gravity_active = False

        self._startup_settle_active = False

        self._handover_active = False

        self._handover_complete = False

        self._handover_validation_lock = False

        return super().stop()


    def fetch_position(
        self,
        refresh=True,
    ):
        """
        正常 request_position 路径：

        1. startup settle
        2. real handover ramp
        3. final HOLD
        """

        qpos = super().fetch_position(
            refresh=refresh
        )

        return self._observe_gravity(qpos, refresh=refresh)

    def _dispatch_real_handover(
        self,
        target_pos,
        torque_ff,
    ):
        """
        handover 专用 MIT dispatch。

        该路径：
        - 不经过 external validation lock；
        - 仍然经过 safety_checker；
        - 只对 J1-J7 加 gravity FF；
        - handover 期间不额外发送 gripper pos-force。
        """

        command_time_s = (
            time.monotonic()
        )

        if (
            self._safety_stop_reason
            is not None
        ):

            self._warn_safety_stop(
                command_time_s
            )

            return False

        target_pos = np.asarray(
            target_pos,
            dtype=np.float64,
        ).reshape(-1)

        torque_ff = np.asarray(
            torque_ff,
            dtype=np.float64,
        ).reshape(-1)

        if (
            target_pos.shape[0]
            < self.num_mit_motors
        ):
            return False

        elapsed_s = max(
            command_time_s
            - self.last_command_time_s,
            0.0,
        )

        dt_s = min(
            elapsed_s,
            base_driver.MAX_COMMAND_DT_S,
        )

        checked_result = (
            self.safety_checker.check(
                target_pos,
                driver=self,
                dt_s=dt_s,
            )
        )

        # handover 必须让 planned command 原样通过。
        # 这里不接受自动修正后的轨迹。

        if not checked_result.is_safe:

            if checked_result.force_stop:

                self._safety_stop_reason = (
                    checked_result.message
                )

                self._warn_safety_stop(
                    command_time_s
                )

            else:

                print(
                    "[HANDOVER] "
                    "safety checker rejected "
                    "planned command",
                    flush=True,
                )

            return False

        mit_params = []

        for i in range(
            self.num_mit_motors
        ):

            tau_i = 0.0

            if (
                i < 7
                and i < torque_ff.shape[0]
            ):

                tau_i = float(
                    torque_ff[i]
                )

            mit_params.append(
                oa.MITParam(
                    self.kps[i],
                    self.kds[i],
                    target_pos[i]
                    + self.joint_offsets[i],
                    0.0,
                    tau_i,
                )
            )

        dispatch_timestamp_ns = (
            time.time_ns()
        )

        self.openarm.get_arm().mit_control_all(
            mit_params
        )

        self.last_command = (
            target_pos.copy()
        )

        self.last_command_time_s = (
            command_time_s
        )

        self.last_command_dispatch_timestamp_ns = (
            dispatch_timestamp_ns
        )

        return True


    def _send_post_motion_gripper(self, desired_position):
        try:

            self.openarm.get_gripper().set_position(
                desired_position[7]
                + self.joint_offsets[7],
                speed_rad_s=(
                    self.gripper_posforce_limits[0]
                ),
                torque_pu=(
                    self.gripper_posforce_limits[1]
                    / 4.5
                ),
            )

        except Exception as e:

            print(
                "[POST-HANDOVER] "
                "gripper command failed "
                "(arm bridge remains active): "
                + repr(e),
                flush=True,
            )

    def send_position(
        self,
        position,
    ):
        """
        正常外部位置命令路径。

        本轮 validation：

        startup：
            validation_lock = False
            gravity_active = False
            -> 原始 driver 行为

        startup 后：
            validation_lock = True
            -> keyboard / smoother 外部动作全部忽略
        """

        # ====================================================
        # Handover lock + post-handover motion bridge
        # ====================================================

        if self._handover_validation_lock:
            return self._send_post_handover_position(position)

        # Original zero-FF path
        # ====================================================

        if not self._gravity_active:

            return super().send_position(
                position
            )

        # ====================================================
        # Normal gravity path
        # ====================================================

        gravity, torque_ff = (
            self._build_feedforward()
        )

        self._maybe_print_gravity(
            gravity,
            torque_ff,
        )

        if self.gravity_dry_run:

            return super().send_position(
                position
            )

        command_time_s = (
            time.monotonic()
        )

        if (
            self._safety_stop_reason
            is not None
        ):

            self._warn_safety_stop(
                command_time_s
            )

            return False

        elapsed_s = max(
            command_time_s
            - self.last_command_time_s,
            0.0,
        )

        dt_s = min(
            elapsed_s,
            base_driver.MAX_COMMAND_DT_S,
        )

        checked_result = (
            self.safety_checker.check(
                position,
                driver=self,
                dt_s=dt_s,
            )
        )

        if not checked_result.is_safe:

            if checked_result.force_stop:

                self._safety_stop_reason = (
                    checked_result.message
                )

                self._warn_safety_stop(
                    command_time_s
                )

                return False

            if (
                checked_result
                .fixed_joint_positions
                is not None
            ):

                position = (
                    checked_result
                    .fixed_joint_positions
                )

        target_pos = np.array(
            position,
            dtype=float,
        )

        # ====================================================
        # One-shot command continuity diagnostic
        # ====================================================

        if not hasattr(
            self,
            "_command_diag_printed",
        ):

            try:

                previous_command = np.asarray(
                    self.last_command,
                    dtype=np.float64,
                ).reshape(-1)

                previous_command_deg = (
                    np.rad2deg(
                        previous_command
                    )
                )

                incoming_target_deg = (
                    np.rad2deg(
                        target_pos
                    )
                )

                print(
                    "[COMMAND DIAG] "
                    "previous_command_deg = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in (
                            previous_command_deg
                        )
                    )
                    + "]",
                    flush=True,
                )

                print(
                    "[COMMAND DIAG] "
                    "incoming_target_deg  = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in (
                            incoming_target_deg
                        )
                    )
                    + "]",
                    flush=True,
                )

                n_diag = min(
                    previous_command_deg.shape[
                        0
                    ],
                    incoming_target_deg.shape[
                        0
                    ],
                )

                print(
                    "[COMMAND DIAG] "
                    "command_delta_deg    = ["
                    + ", ".join(
                        f"{v:+.2f}"
                        for v in (
                            incoming_target_deg[
                                :n_diag
                            ]
                            - previous_command_deg[
                                :n_diag
                            ]
                        )
                    )
                    + "]",
                    flush=True,
                )

                latest_state = getattr(
                    self,
                    "latest_state",
                    None,
                )

                if (
                    isinstance(
                        latest_state,
                        dict,
                    )
                    and "qpos"
                    in latest_state
                ):

                    actual_qpos = np.asarray(
                        latest_state["qpos"],
                        dtype=np.float64,
                    ).reshape(-1)

                    actual_deg = (
                        np.rad2deg(
                            actual_qpos
                        )
                    )

                    print(
                        "[COMMAND DIAG] "
                        "actual_deg           = ["
                        + ", ".join(
                            f"{v:+.2f}"
                            for v in (
                                actual_deg
                            )
                        )
                        + "]",
                        flush=True,
                    )

                    n_actual = min(
                        previous_command_deg.shape[
                            0
                        ],
                        actual_deg.shape[
                            0
                        ],
                    )

                    print(
                        "[COMMAND DIAG] "
                        "prev_minus_actual    = ["
                        + ", ".join(
                            f"{v:+.2f}"
                            for v in (
                                previous_command_deg[
                                    :n_actual
                                ]
                                - actual_deg[
                                    :n_actual
                                ]
                            )
                        )
                        + "]",
                        flush=True,
                    )

            except Exception as e:

                print(
                    "[COMMAND DIAG] failed: "
                    + repr(
                        e
                    ),
                    flush=True,
                )

            self._command_diag_printed = True

        # ====================================================
        # Build MIT command
        # ====================================================

        torque_command = np.zeros(
            self.num_mit_motors,
            dtype=np.float64,
        )

        n_arm = min(
            7,
            self.num_mit_motors,
        )

        torque_command[
            :n_arm
        ] = torque_ff[
            :n_arm
        ]

        mit_params = [
            oa.MITParam(
                self.kps[i],
                self.kds[i],
                target_pos[i]
                + self.joint_offsets[i],
                0.0,
                float(
                    torque_command[i]
                ),
            )
            for i in range(
                self.num_mit_motors
            )
        ]

        dispatch_timestamp_ns = (
            time.time_ns()
        )

        self.openarm.get_arm().mit_control_all(
            mit_params
        )

        # ====================================================
        # Gripper position-force mode
        # ====================================================

        if self.gripper_posforce:

            self.openarm.get_gripper().set_position(
                target_pos[-1]
                + self.joint_offsets[-1],
                speed_rad_s=(
                    self.gripper_posforce_limits[
                        0
                    ]
                ),
                torque_pu=(
                    self.gripper_posforce_limits[
                        1
                    ]
                    / 4.5
                ),
            )

        # ====================================================
        # Original bookkeeping
        # ====================================================

        self.last_command = (
            target_pos
        )

        self.last_command_time_s = (
            command_time_s
        )

        self.last_command_dispatch_timestamp_ns = (
            dispatch_timestamp_ns
        )

        self.set_latest_state(
            timeout_us=300
        )

        return True
