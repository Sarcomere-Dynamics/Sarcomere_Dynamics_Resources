# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

# ruff: noqa
# fmt: off

"""GENERATED FILE, DO NOT EDIT. Changes made here are overwritten and fail the tests.

Source: robots.yaml and motors.yaml in the Sarcomere protocols repository
(Sarcomere-Dynamics/artus_systems_protocols), which the firmware is built from too.
Generator: tools/gen_protocol.py there. To change a value: edit the YAML in that
repository, run the generator, then run tools/sync_protocols.py in artusapi.
No access to that repository? Open an issue instead of editing this file.

What the per-joint effort (Modbus registers 50 / 250) is on each robot, and the
range the firmware will act on. The firmware turns effort into motor current and
enforces the current limits itself; nothing here is needed to do that.

    kind      'torque' (revolute joint) or 'force' (prismatic joint)
    unit      'Nm' or 'N'
    max       largest magnitude worth sending; more is clamped by the firmware
    default   value to send when the caller gives none (0 = leave the firmware's
              own limit in place)
"""

# sha256 of this file with the value below left empty (tests/test_protocol_generated.py)
GENERATED_SHA256 = "f642c0ff3bee3c0b9049ef1c778d0eb4c1eb7be8787783e8f37f80d35fa8d86b"

ROBOT_EFFORT = {
    "dex": {
        "kind": "torque",
        "unit": "Nm",
        "at": "joint",
        "joints": [
            {"index": 0, "name": "thumb_spread", "max": 1.1, "default": 0.0},
            {"index": 1, "name": "thumb_flex", "max": 1.1, "default": 0.0},
            {"index": 2, "name": "thumb_d2", "max": 0.51, "default": 0.0},
            {"index": 3, "name": "thumb_d1", "max": 0.5, "default": 0.0},
            {"index": 4, "name": "index_spread", "max": 1.07, "default": 0.0},
            {"index": 5, "name": "index_flex", "max": 1.0, "default": 0.0},
            {"index": 6, "name": "index_d2", "max": 0.47, "default": 0.0},
            {"index": 7, "name": "middle_spread", "max": 1.07, "default": 0.0},
            {"index": 8, "name": "middle_flex", "max": 1.0, "default": 0.0},
            {"index": 9, "name": "middle_d2", "max": 0.47, "default": 0.0},
            {"index": 10, "name": "ring_spread", "max": 1.07, "default": 0.0},
            {"index": 11, "name": "ring_flex", "max": 1.0, "default": 0.0},
            {"index": 12, "name": "ring_d2", "max": 0.47, "default": 0.0},
            {"index": 13, "name": "pinky_spread", "max": 1.07, "default": 0.0},
            {"index": 14, "name": "pinky_flex", "max": 1.0, "default": 0.0},
            {"index": 15, "name": "pinky_d2", "max": 0.47, "default": 0.0},
            {"index": 16, "name": "wrist_pitch", "max": 1.92, "default": 0.0},
            {"index": 17, "name": "wrist_yaw", "max": 2.27, "default": 0.0},
        ],
    },
    "talos": {
        "kind": "torque",
        "unit": "Nm",
        "at": "joint",
        "joints": [
            {"index": 0, "name": "thumb_spread", "max": 0.8, "default": 0.45, "max_by_variant": {"DOUBLE_START": 0.8, "SINGLE_START": 1.57}},
            {"index": 1, "name": "thumb_flex", "max": 0.8, "default": 0.45, "max_by_variant": {"DOUBLE_START": 0.8, "SINGLE_START": 1.57}},
            {"index": 2, "name": "index_flex", "max": 0.8, "default": 0.45, "max_by_variant": {"DOUBLE_START": 0.8, "SINGLE_START": 1.61}},
            {"index": 3, "name": "middle_flex", "max": 0.8, "default": 0.45, "max_by_variant": {"DOUBLE_START": 0.8, "SINGLE_START": 1.61}},
            {"index": 4, "name": "ring_flex", "max": 0.8, "default": 0.45, "max_by_variant": {"DOUBLE_START": 0.8, "SINGLE_START": 1.61}},
            {"index": 5, "name": "pinky_flex", "max": 0.8, "default": 0.45, "max_by_variant": {"DOUBLE_START": 0.8, "SINGLE_START": 1.61}},
        ],
    },
    "scorpion": {
        "kind": "force",
        "unit": "N",
        "at": "jaws",
        "joints": [
            {"index": 0, "name": "gripper_joint", "max": 100.0, "default": 20.0},
        ],
    },
}

# Joint speed (Modbus registers for target / feedback velocity), in the host's unit.
#     max       largest speed worth sending for the joint
#     default   speed to use when the caller gives none
ROBOT_SPEED = {
    "dex": {
        "unit": "deg/s",
        "joints": [
            {"index": 0, "name": "thumb_spread", "max": 693, "default": 150},
            {"index": 1, "name": "thumb_flex", "max": 693, "default": 150},
            {"index": 2, "name": "thumb_d2", "max": 692, "default": 150},
            {"index": 3, "name": "thumb_d1", "max": 751, "default": 150},
            {"index": 4, "name": "index_spread", "max": 714, "default": 150},
            {"index": 5, "name": "index_flex", "max": 714, "default": 150},
            {"index": 6, "name": "index_d2", "max": 624, "default": 150},
            {"index": 7, "name": "middle_spread", "max": 714, "default": 150},
            {"index": 8, "name": "middle_flex", "max": 714, "default": 150},
            {"index": 9, "name": "middle_d2", "max": 624, "default": 150},
            {"index": 10, "name": "ring_spread", "max": 714, "default": 150},
            {"index": 11, "name": "ring_flex", "max": 714, "default": 150},
            {"index": 12, "name": "ring_d2", "max": 624, "default": 150},
            {"index": 13, "name": "pinky_spread", "max": 714, "default": 150},
            {"index": 14, "name": "pinky_flex", "max": 714, "default": 150},
            {"index": 15, "name": "pinky_d2", "max": 624, "default": 150},
            {"index": 16, "name": "wrist_pitch", "max": 1071, "default": 150},
            {"index": 17, "name": "wrist_yaw", "max": 908, "default": 150},
        ],
    },
    "talos": {
        "unit": "deg/s",
        "joints": [
            {"index": 0, "name": "thumb_spread", "max": 252, "default": 200, "max_by_variant": {"DOUBLE_START": 504, "SINGLE_START": 252}},
            {"index": 1, "name": "thumb_flex", "max": 252, "default": 200, "max_by_variant": {"DOUBLE_START": 504, "SINGLE_START": 252}},
            {"index": 2, "name": "index_flex", "max": 252, "default": 200, "max_by_variant": {"DOUBLE_START": 504, "SINGLE_START": 252}},
            {"index": 3, "name": "middle_flex", "max": 252, "default": 200, "max_by_variant": {"DOUBLE_START": 504, "SINGLE_START": 252}},
            {"index": 4, "name": "ring_flex", "max": 252, "default": 200, "max_by_variant": {"DOUBLE_START": 504, "SINGLE_START": 252}},
            {"index": 5, "name": "pinky_flex", "max": 252, "default": 200, "max_by_variant": {"DOUBLE_START": 504, "SINGLE_START": 252}},
        ],
    },
    "scorpion": {
        "unit": "mm/s",
        "joints": [
            {"index": 0, "name": "gripper_joint", "max": 70, "default": 50},
        ],
    },
}


def speed_max(robot, joint_name):
    """Largest speed for one joint of `robot`, in its unit (see ROBOT_SPEED)."""
    for joint in ROBOT_SPEED[robot]["joints"]:
        if joint["name"] == joint_name:
            return joint["max"]
    raise KeyError(f"{robot} has no joint {joint_name!r}")


def effort_max(robot, joint_name):
    """Largest effort magnitude for one joint of `robot` (see ROBOT_EFFORT)."""
    for joint in ROBOT_EFFORT[robot]["joints"]:
        if joint["name"] == joint_name:
            return joint["max"]
    raise KeyError(f"{robot} has no joint {joint_name!r}")
