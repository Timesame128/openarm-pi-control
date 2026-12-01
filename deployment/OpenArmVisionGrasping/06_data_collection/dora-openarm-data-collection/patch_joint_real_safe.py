from pathlib import Path


MAIN_FILE = Path(
    "nodes/dora-openarm-keyboard/"
    "src/dora_openarm_keyboard/main.py"
)


START_MARKER = """            # ------------------------------------------------
            # Initialize joint target
            # ------------------------------------------------
"""


END_MARKER = """            last_joint_command[
                "index"
            ] = joint_index
"""


NEW_BLOCK = """            # ------------------------------------------------
            # Resolve selected joint
            # ------------------------------------------------

            joint_index, direction = (
                JOINT_KEY_MAP[key]
            )

            # ------------------------------------------------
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


def main():
    if not MAIN_FILE.exists():
        raise FileNotFoundError(
            f"Cannot find: {MAIN_FILE}"
        )

    text = MAIN_FILE.read_text(
        encoding="utf-8"
    )

    # Already patched
    if (
        "# Real-arm-safe single-joint command"
        in text
    ):
        print(
            "JOINT SAFE PATCH ALREADY EXISTS"
        )
        return

    if START_MARKER not in text:
        raise RuntimeError(
            "Cannot find Joint-mode start marker. "
            "No file changes were made."
        )

    start = text.index(
        START_MARKER
    )

    try:
        end = text.index(
            END_MARKER,
            start,
        )
    except ValueError:
        raise RuntimeError(
            "Cannot find Joint-mode end marker. "
            "No file changes were made."
        )

    old_block = text[
        start:end
    ]

    print(
        "Found old Joint-mode block:"
    )
    print("-" * 60)
    print(old_block)
    print("-" * 60)

    new_text = (
        text[:start]
        + NEW_BLOCK
        + text[end:]
    )

    MAIN_FILE.write_text(
        new_text,
        encoding="utf-8",
    )

    print()
    print(
        "JOINT SAFE PATCH APPLIED"
    )
    print(
        f"Modified: {MAIN_FILE}"
    )


if __name__ == "__main__":
    main()
