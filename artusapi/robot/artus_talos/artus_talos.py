# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

from typing import Any

from ...sensors import ForceSensor
from ..artus_base.artus_base import ArtusBase


class ArtusTalos(ArtusBase):
    """ARTUS Talos hand model: 6 joints with per-finger force sensors."""

    def __init__(self, type: str | None, logger: Any):
        """Initializes the ARTUS Talos joint model, force sensors, and defaults.

        Args:
            joint_max_angles: Maximum angle per joint (6 values: thumb
                spread/flex, index, middle, ring, pinky flex).
            joint_min_angles: Minimum angle per joint.
            joint_default_angles: Default (home) angle per joint.
            joint_rotation_directions: +1/-1 rotation multiplier per joint.
            joint_forces: Per-joint force values (unused by base
                construction).
            joint_names: Ordered joint name strings.
            number_of_joints: Total number of joints (6).
            logger: Optional logger instance passed through to ``ArtusBase``.
        """
        self.LEFT_ROTATION_DIRECTIONS = [-1, 1, 1, 1, 1, 1]
        self.RIGHT_ROTATION_DIRECTIONS = [1, 1, 1, 1, 1, 1]

        match type:
            case "left":
                self.joint_rotation_directions = self.LEFT_ROTATION_DIRECTIONS
            case "right":
                self.joint_rotation_directions = self.RIGHT_ROTATION_DIRECTIONS
            case _:
                self.joint_rotation_directions = self.LEFT_ROTATION_DIRECTIONS

        super().__init__(
            joint_max_angles=[56.25, 90, 90, 90, 90, 90],
            joint_min_angles=[-56.25, 0, 0, 0, 0, 0],
            joint_default_angles=[],
            joint_rotation_directions=self.joint_rotation_directions,
            joint_forces=[],
            joint_names=[
                "thumb_spread",
                "thumb_flex",
                "index_flex",
                "middle_flex",
                "ring_flex",
                "pinky_flex",
            ],
            number_of_joints=6,
            number_of_controllers=6,
            logger=logger or None,
        )

        # one motor board per joint, in joint order (per-motor registers 710+)
        self.motor_names = list(self.joint_names)

        # force sensor init
        self.force_sensors = {}
        fingers = ["thumb", "index", "middle", "ring", "pinky"]
        indices = [[0, 1], [2], [3], [4], [5]]

        for i in range(len(fingers)):
            self.force_sensors[fingers[i]] = {
                "data": ForceSensor(),
                "indices": indices[i],
            }

        # add force sensor feedback type
        self.available_feedback_types.append("feedback_force_sensor_start_reg")

        # speeds (deg/s), from the protocol definitions
        # (common/artus_protocol_robots.py; never typed here)
        self._load_speed_ranges("talos")

        # effort = joint torque (Nm), from the protocol definitions
        # (common/artus_protocol_robots.py; never typed here). Was fingertip
        # force (N), 2..40, until the firmware moved to joint torque.
        self._load_effort_ranges("talos")
