# Copyright 2026 Enactic, Inc.
# Licensed under the Apache License, Version 2.0.
# http://www.apache.org/licenses/LICENSE-2.0
#
# Modified integration, 2026-11-10: selected pure definitions were extracted
# from the user-provided Dora collection checkout into this dependency-light
# module. Definitions below are unchanged; GUI, driver, Dora and Arrow imports
# and all runtime startup/writer code are excluded. See vendor/dora_collection.
"""Reused upstream data containers, keyboard map and Arrow-like qpos parser."""
import dataclasses
from dataclasses import dataclass, field
from numpy.typing import ArrayLike

# Source: nodes/dora-openarm-keyboard/src/dora_openarm_keyboard/main.py:29-40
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

# Source: nodes/dora-openarm-keyboard/src/dora_openarm_keyboard/main.py:136-222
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

# Source: nodes/dora-openarm-keyboard/src/dora_openarm_keyboard/main.py:243-260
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

# Source: nodes/dora-openarm-dataset-recorder/src/dora_openarm_dataset_recorder/main.py:34-53
@dataclass
class Episode:
    """Episode related data."""

    number: int = 0
    success: bool = False
    task_index: int = 0

    right_action_timestamps: ArrayLike = field(default_factory=list)
    right_actions: ArrayLike = field(default_factory=list)
    right_observation_timestamps: ArrayLike = field(default_factory=list)
    right_observations: ArrayLike = field(default_factory=list)
    left_action_timestamps: ArrayLike = field(default_factory=list)
    left_actions: ArrayLike = field(default_factory=list)
    left_observation_timestamps: ArrayLike = field(default_factory=list)
    left_observations: ArrayLike = field(default_factory=list)
    elevation_action_timestamps: ArrayLike = field(default_factory=list)
    elevation_actions: ArrayLike = field(default_factory=list)
    elevation_observation_timestamps: ArrayLike = field(default_factory=list)
    elevation_observations: ArrayLike = field(default_factory=list)

# Source: nodes/dora-openarm-data-collection-ui/src/dora_openarm_data_collection_ui/main.py:58-68
@dataclasses.dataclass
class State:
    """The current state."""

    collecting: bool = False
    running: bool = True
    episode_number: int = 0
    task_index: int = 0
    task_title: str = ""
    arm_status_right: str = "stopped"
    arm_status_left: str = "stopped"
