from pathlib import Path


MAIN_FILE = Path(
    "nodes/dora-openarm-keyboard/"
    "src/dora_openarm_keyboard/main.py"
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

    marker = (
        "Persistent Joint target:"
    )

    if marker in text:
        print(
            "PERSISTENT JOINT TARGET "
            "PATCH ALREADY EXISTS"
        )
        return

    old = """            # ------------------------------------------------
            # Real-arm-safe single-joint command
            #
            # Every key press starts from the latest REAL qpos.
            #
            # All non-selected joints remain at their current
            # real positions.
            #
            # Only the selected joint changes by one step.
            # ------------------------------------------------

            joint_target = (
                latest_qpos.copy()
            )

            joint_target[
                joint_index
            ] += (
                direction
                * JOINT_STEP_RAD
            )
"""

    new = """            # ------------------------------------------------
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

            joint_target[
                joint_index
            ] += (
                direction
                * JOINT_STEP_RAD
            )
"""

    text = replace_once(
        text,
        old,
        new,
        "joint-command patch",
    )

    MAIN_FILE.write_text(
        text,
        encoding="utf-8",
    )

    print(
        "PERSISTENT JOINT TARGET PATCH APPLIED"
    )

    print(
        f"Modified: {MAIN_FILE}"
    )


if __name__ == "__main__":
    main()
