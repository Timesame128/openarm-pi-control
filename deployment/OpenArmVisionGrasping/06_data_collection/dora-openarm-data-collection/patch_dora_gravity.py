from pathlib import Path


MAIN_FILE = Path(
    "nodes/dora-openarm/"
    "src/dora_openarm/main.py"
)


def replace_once(
    text,
    old,
    new,
    name,
):
    count = text.count(old)

    if count != 1:
        raise RuntimeError(
            f"{name}: expected "
            f"1 match, found {count}"
        )

    return text.replace(
        old,
        new,
        1,
    )


def main():
    text = MAIN_FILE.read_text(
        encoding="utf-8"
    )

    if (
        "--gravity-compensation"
        in text
    ):
        print(
            "GRAVITY MAIN PATCH "
            "ALREADY EXISTS"
        )
        return

    # ========================================================
    # Add CLI arguments
    # ========================================================

    old = '''    parser.add_argument(
        "--start-on-startup",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Start the arm on startup.",
    )
    args = parser.parse_args()
'''

    new = '''    parser.add_argument(
        "--start-on-startup",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Start the arm on startup.",
    )

    parser.add_argument(
        "--gravity-compensation",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Enable MuJoCo gravity "
            "feedforward."
        ),
    )

    parser.add_argument(
        "--gravity-dry-run",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "Calculate and print gravity "
            "feedforward but do not send "
            "torque to the motors."
        ),
    )

    parser.add_argument(
        "--gravity-scale",
        type=float,
        default=0.25,
        help=(
            "Gravity feedforward scale "
            "(default: 0.25)."
        ),
    )

    parser.add_argument(
        "--gravity-model",
        type=pathlib.Path,
        default=pathlib.Path(
            "lib/openarm_mujoco/v2/"
            "openarm_bimanual.xml"
        ),
        help=(
            "MuJoCo OpenArm model used "
            "for gravity calculation."
        ),
    )

    args = parser.parse_args()
'''

    text = replace_once(
        text,
        old,
        new,
        "CLI argument patch",
    )

    # ========================================================
    # Add validation
    # ========================================================

    old = '''    if args.align_delta_limit <= 0.0:
        parser.error("--align-delta-limit must be positive")
    node = dora.Node()
'''

    new = '''    if args.align_delta_limit <= 0.0:
        parser.error("--align-delta-limit must be positive")

    if not (
        0.0
        <= args.gravity_scale
        <= 1.0
    ):
        parser.error(
            "--gravity-scale must be "
            "between 0.0 and 1.0"
        )

    gravity_requested = (
        args.gravity_compensation
        or args.gravity_dry_run
    )

    if (
        gravity_requested
        and not args.gravity_model.exists()
    ):
        parser.error(
            "Gravity model does not exist: "
            f"{args.gravity_model}"
        )

    node = dora.Node()
'''

    text = replace_once(
        text,
        old,
        new,
        "validation patch",
    )

    # ========================================================
    # Add driver factory
    # ========================================================

    old = '''    name = f"{args.side}_arm"
    config = openarm_driver.Config(args.config)
    align_threshold = args.align_threshold
'''

    new = '''    name = f"{args.side}_arm"
    config = openarm_driver.Config(args.config)

    def create_driver():
        if gravity_requested:

            from dora_openarm.gravity_driver import (
                GravityCompensatedDriver,
            )

            return GravityCompensatedDriver(
                name,
                config,
                can_interface=args.can_interface,
                gravity_model=args.gravity_model,
                gravity_scale=args.gravity_scale,
                gravity_dry_run=(
                    args.gravity_dry_run
                ),
            )

        return (
            openarm_driver.SingleArmDriver(
                name,
                config,
                can_interface=(
                    args.can_interface
                ),
            )
        )

    align_threshold = args.align_threshold
'''

    text = replace_once(
        text,
        old,
        new,
        "driver factory patch",
    )

    # ========================================================
    # Replace startup driver creation
    # ========================================================

    old = '''        arm = openarm_driver.SingleArmDriver(
            name, config, can_interface=args.can_interface
        )
'''

    new = '''        arm = create_driver()
'''

    text = replace_once(
        text,
        old,
        new,
        "startup driver patch",
    )

    # ========================================================
    # Replace command=start driver creation
    # ========================================================

    old = '''                arm = openarm_driver.SingleArmDriver(
                    name, config, can_interface=args.can_interface
                )
'''

    new = '''                arm = create_driver()
'''

    text = replace_once(
        text,
        old,
        new,
        "restart driver patch",
    )

    MAIN_FILE.write_text(
        text,
        encoding="utf-8",
    )

    print(
        "DORA GRAVITY PATCH APPLIED"
    )

    print(
        "Modified:",
        MAIN_FILE,
    )


if __name__ == "__main__":
    main()
