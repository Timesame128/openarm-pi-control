from pathlib import Path


MAIN_FILE = Path(
    "nodes/dora-openarm-smoother/"
    "src/dora_openarm_smoother/main.py"
)


def replace_once(text, old, new, name):
    count = text.count(old)

    if count != 1:
        raise RuntimeError(
            f"{name}: expected exactly 1 match, "
            f"found {count}. No changes written."
        )

    return text.replace(
        old,
        new,
        1,
    )


def main():
    if not MAIN_FILE.exists():
        raise FileNotFoundError(
            f"Cannot find: {MAIN_FILE}"
        )

    text = MAIN_FILE.read_text(
        encoding="utf-8"
    )

    if "[HOLD] qtorque" in text:
        print(
            "QTORQUE PATCH ALREADY EXISTS"
        )
        return

    # ========================================================
    # 1. Add latest_qtorque
    # ========================================================

    old = """    latest_actual = None

    current_command = None
"""

    new = """    latest_actual = None

    latest_qtorque = None

    current_command = None
"""

    text = replace_once(
        text,
        old,
        new,
        "runtime-state patch",
    )

    # ========================================================
    # 2. Parse follower-right/state
    # ========================================================

    old = """            continue

        # ====================================================
        # New target
        # ====================================================

        if event_id == "target_position":
"""

    new = """            continue

        # ====================================================
        # Full robot state
        # ====================================================

        if event_id == "state":

            try:
                value = event["value"]

                if (
                    isinstance(value, pa.StructArray)
                    and "qtorque" in value.type.names
                ):

                    qtorque = np.asarray(
                        value.field(
                            "qtorque"
                        )[0].values,
                        dtype=np.float64,
                    ).reshape(-1)

                    if (
                        qtorque.shape == (8,)
                        and np.all(
                            np.isfinite(
                                qtorque
                            )
                        )
                    ):
                        latest_qtorque = (
                            qtorque.copy()
                        )

            except Exception as e:

                print(
                    "[SMOOTHER] state parse error: "
                    + repr(e),
                    flush=True,
                )

            continue

        # ====================================================
        # New target
        # ====================================================

        if event_id == "target_position":
"""

    text = replace_once(
        text,
        old,
        new,
        "state-input patch",
    )

    # ========================================================
    # 3. Print qtorque during HOLD
    # ========================================================

    old = """                print(
                    "[HOLD] error_deg  = "
                    + format_deg(
                        error
                    )
                    + " | max="
                    + f"{np.max(np.abs(error_deg)):.3f} deg",
                    flush=True,
                )
"""

    new = """                print(
                    "[HOLD] error_deg  = "
                    + format_deg(
                        error
                    )
                    + " | max="
                    + f"{np.max(np.abs(error_deg)):.3f} deg",
                    flush=True,
                )

                if latest_qtorque is not None:

                    print(
                        "[HOLD] qtorque   = ["
                        + ", ".join(
                            f"{v:+.3f}"
                            for v
                            in latest_qtorque
                        )
                        + "]",
                        flush=True,
                    )
"""

    text = replace_once(
        text,
        old,
        new,
        "hold-qtorque patch",
    )

    MAIN_FILE.write_text(
        text,
        encoding="utf-8",
    )

    print(
        "QTORQUE PATCH APPLIED"
    )

    print(
        f"Modified: {MAIN_FILE}"
    )


if __name__ == "__main__":
    main()
