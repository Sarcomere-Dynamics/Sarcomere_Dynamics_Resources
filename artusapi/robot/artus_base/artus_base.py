# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

import logging
import warnings

from ...common.artus_protocol_robots import ROBOT_EFFORT, ROBOT_SPEED
from ...common.legacy import LegacyName
from ...common.modbus_map import ModbusMap

"""Base robot model shared by all ARTUS BLDC-actuated hand variants."""


class ArtusBase:
    """Base class defining joint layout, limits, and the ``Joint`` data model.

    Subclasses (ArtusTalos, ArtusLite, ArtusScorpion, ArtusDex, ...) extend
    this with force sensor configuration and velocity/effort defaults.

    Attributes:
        force_sensors: Dict of per-finger force sensor data, or None if the
            variant has no force sensors.
        joint_max_angles: List of maximum angle limits per joint.
        joint_min_angles: List of minimum angle limits per joint.
        joint_default_angles: List of default (home) angles per joint.
        joint_rotation_directions: List of +1/-1 rotation direction
            multipliers per joint.
        joint_forces: List of per-joint force values (currently unused by
            base construction).
        joint_names: Ordered list of joint name strings.
        number_of_joints: Total number of joints on the hand.
        number_of_controllers: Number of actuator controllers (defaults to
            ``number_of_joints`` if not given).
        hand_joints: Dict mapping joint name to a ``Joint`` instance.
        Joint: Inner class used to represent a single joint's state.
    """

    def __init__(
        self,
        joint_max_angles: list[int],
        joint_min_angles: list[int],
        joint_default_angles: list[int],
        joint_rotation_directions: list[int],
        joint_forces: list[int],
        joint_names: list[str],
        number_of_joints: int,
        number_of_controllers: int,
        logger=None,
    ):
        """Initializes joint limits/defaults and builds the joint dictionary.

        Args:
            joint_max_angles: Maximum angle (or stroke) limit per joint.
            joint_min_angles: Minimum angle (or stroke) limit per joint.
            joint_default_angles: Default (home) angle per joint.
            joint_rotation_directions: +1/-1 multiplier applied to target
                angles per joint, used to mirror left/right hands.
            joint_forces: Per-joint force values (unused by base
                construction; freed after ``_create_hand``).
            joint_names: Ordered joint name strings.
            number_of_joints: Total number of joints on the hand.
            number_of_controllers: Number of actuator controllers. Defaults
                to ``number_of_joints`` if not provided.
            logger: Optional logger instance; a module logger is created if
                not provided.
        """

        self.force_sensors = None

        if not logger:
            self.logger = logging.getLogger(__name__)
        else:
            self.logger = logger
        self.available_feedback_types = [
            "feedback_position_start_reg",
            "feedback_effort_start_reg",
            "feedback_velocity_start_reg",
            "feedback_temperature_start_reg",
            "feedback_voltage_start_reg",
        ]

        self.joint_max_angles = joint_max_angles
        self.joint_min_angles = joint_min_angles
        self.joint_default_angles = joint_default_angles
        self.joint_rotation_directions = joint_rotation_directions
        self.joint_forces = joint_forces
        self.joint_names = joint_names
        self.number_of_joints = number_of_joints
        self.number_of_controllers = number_of_controllers
        # Motor boards in the master's actuator order, for the per-motor
        # diagnostics registers (710+). None = the robot's firmware does not
        # expose them (or they are not mapped yet).
        self.motor_names: list[str] | None = None
        # Unit of joint position, target and feedback. A prismatic robot
        # overrides it (Scorpion: jaw stroke in mm).
        self.position_unit = "deg"

        class Joint:
            """Mutable state container for a single joint's targets and feedback."""

            def __init__(
                self,
                index: int,
                min_angle: int,
                max_angle: int,
                default_angle: int,
                target_angle: int,
                target_effort: int,
                temperature: int,
                joint_rotation_direction: int,
            ):
                """Initializes a joint's limits, targets, and feedback fields.

                Args:
                    index: Zero-based joint index, matching Modbus ordering.
                    min_angle: Minimum allowed target angle (or stroke).
                    max_angle: Maximum allowed target angle (or stroke).
                    default_angle: Default (home) angle.
                    target_angle: Initial target angle.
                    target_effort: Initial target effort (torque or force,
                        depending on the robot).
                    temperature: Initial feedback temperature value.
                    joint_rotation_direction: +1/-1 multiplier applied to
                        target angles.
                """
                self.index = index
                self.min_angle = min_angle
                self.max_angle = max_angle
                self.default_angle = default_angle
                self.target_angle = target_angle
                self.target_effort = target_effort
                # Effort range for this joint; None until the robot model loads
                # it (ArtusBase._load_effort_ranges).
                self.max_effort = None
                self.min_effort = None
                self.default_effort = None
                # Speed range for this joint, in the robot's speed unit; None
                # until the robot model loads it (ArtusBase._load_speed_ranges).
                self.max_velocity = None
                self.min_velocity = None
                self.default_velocity = None
                self.target_velocity = None
                self.feedback_angle = 0
                self.feedback_current = 0
                self.feedback_velocity = 0
                self.feedback_effort = 0.0
                self.feedback_temperature = temperature
                self.joint_rotation_direction = joint_rotation_direction

            def __str__(self):
                """Returns a short human-readable summary of index and target angle."""
                return (
                    "Index: "
                    + str(self.index)
                    + "Target Angle: "
                    + str(self.target_angle)
                )

            # v3.0.3 names of the effort fields, read and written through
            target_force = LegacyName("target_effort")
            feedback_force = LegacyName("feedback_effort")
            max_force = LegacyName("max_effort")
            min_force = LegacyName("min_effort")
            default_force = LegacyName("default_effort")

        self.Joint = Joint

        self._create_hand()

    def _create_hand(self):
        """Builds ``self.hand_joints`` from the configured per-joint limit lists.

        Frees the now-unneeded configuration lists
        (``joint_max_angles``, ``joint_min_angles``, ``joint_default_angles``,
        ``joint_rotation_directions``, ``joint_forces``) after populating
        ``hand_joints``.
        """
        self.hand_joints = {}
        for joint_index, joint_name in enumerate(self.joint_names):
            self.hand_joints[joint_name] = self.Joint(
                index=joint_index,
                min_angle=self.joint_min_angles[joint_index],
                max_angle=self.joint_max_angles[joint_index],
                default_angle=0,
                target_angle=0,
                target_effort=0,
                temperature=0,
                joint_rotation_direction=self.joint_rotation_directions[joint_index],
            )

        # free up mem
        del (
            self.joint_max_angles,
            self.joint_min_angles,
            self.joint_default_angles,
            self.joint_rotation_directions,
            self.joint_forces,
        )

    def _effort_from_target_dict(self, target_data: dict):
        """Returns the effort value from a joint target dict, or None if absent.

        Accepts ``target_effort`` (preferred) or the legacy ``target_force``.
        If both are present, ``target_effort`` is used.

        Args:
            target_data: Per-joint target dict from ``set_joint_targets``.

        Returns:
            The effort value, or None if neither key is present.
        """
        if "target_effort" in target_data:
            if "target_force" in target_data:
                self.logger.debug(
                    "Both target_effort and target_force set; using target_effort"
                )
            return target_data["target_effort"]
        if "target_force" in target_data:
            return target_data["target_force"]
        return None

    def set_joint_targets(self, joints: dict):
        """Sets target angle/velocity/effort on joints, addressed by index.

        Sorts the input by joint index (skipping the sort for a single-item
        dict), applies each joint's rotation direction to target_angle, and
        clamps the results to the configured joint limits.

        Args:
            joints: Dict keyed by arbitrary key, each value a dict
                containing an ``index`` and any combination of
                ``target_angle``, ``target_velocity``, ``target_effort``
                or the legacy ``target_force``. Entries whose index is
                out of range are skipped.

        Returns:
            Bitmask of which control types were set: bit 2 (0b100) for
            target_angle, bit 1 (0b10) for target_velocity, bit 0 (0b1) for
            target_effort.
        """
        # verify that items are in order of index
        available_control = 0
        # INSERT_YOUR_CODE
        if len(joints) == 1:
            sorted_items = joints.items()
        else:
            sorted_items = sorted(joints.items(), key=lambda x: x[1]["index"])
        # sorted_items = sorted(joints.items(), key=lambda x:x[1]['index'])
        ordered_joint_angles = {key: value for key, value in sorted_items}
        # set values based on index
        for target_data in ordered_joint_angles.values():
            if (
                target_data["index"] >= self.number_of_joints
            ):  # if trying to give more than the available joints, skip
                self.logger.debug(
                    f"Trying to set joint {target_data['index']} which is greater than the available joints ({self.number_of_joints})"
                )
                continue

            # fill data based on control type
            if "target_angle" in target_data:
                available_control |= 0b100
                self.hand_joints[
                    self.joint_names[target_data["index"]]
                ].target_angle = (
                    target_data["target_angle"]
                    * self.hand_joints[
                        self.joint_names[target_data["index"]]
                    ].joint_rotation_direction
                )
                self.logger.debug(
                    f"Setting target angle for {self.joint_names[target_data['index']]} to {target_data['target_angle']}"
                )
            if "target_velocity" in target_data:
                available_control |= 0b10
                self.hand_joints[
                    self.joint_names[target_data["index"]]
                ].target_velocity = target_data["target_velocity"]
                self.logger.debug(
                    f"Setting target velocity for {self.joint_names[target_data['index']]} to {target_data['target_velocity']}"
                )
            effort = self._effort_from_target_dict(target_data)
            if effort is not None:
                available_control |= 0b1
                joint_name = self.joint_names[target_data["index"]]
                self.hand_joints[joint_name].target_effort = effort
                self.logger.debug(f"Setting target effort for {joint_name} to {effort}")
        self._check_joint_limits(self.hand_joints)

        return available_control

    def set_joint_targets_by_name(self, joints: dict):
        """Sets target angle/velocity/effort on joints, addressed by name.

        Applies each joint's rotation direction to target_angle and clamps
        the results to the configured joint limits.

        Args:
            joints: Dict keyed by joint name, each value a dict
                containing any combination of ``target_angle``,
                ``target_velocity``, ``target_effort`` or the legacy
                ``target_force``. Names not in ``self.joint_names`` are
                skipped.

        Returns:
            Bitmask of which control types were set: bit 2 (0b100) for
            target_angle, bit 1 (0b10) for target_velocity, bit 0 (0b1) for
            target_effort.
        """
        available_control = 0
        # set values based on names
        for name, target_data in joints.items():
            if (
                name not in self.joint_names
            ):  # if trying to give more than the available joints, skip
                self.logger.debug(
                    f"Trying to set joint {target_data['index']} which is greater than the available joints ({self.number_of_joints})"
                )
                continue

            # fill data based on control type
            if "target_angle" in target_data:
                available_control |= 0b100
                self.hand_joints[name].target_angle = (
                    target_data["target_angle"]
                    * self.hand_joints[name].joint_rotation_direction
                )
                self.logger.debug(
                    f"Setting target angle for {name} to {target_data['target_angle']}"
                )
            if "target_velocity" in target_data:
                available_control |= 0b10
                self.hand_joints[name].target_velocity = target_data["target_velocity"]
                self.logger.debug(
                    f"Setting target velocity for {name} to {target_data['target_velocity']}"
                )
            effort = self._effort_from_target_dict(target_data)
            if effort is not None:
                available_control |= 0b1
                self.hand_joints[name].target_effort = effort
                self.logger.debug(f"Setting target effort for {name} to {effort}")

        self._check_joint_limits(self.hand_joints)

        return available_control

    def _check_joint_limits(self, joints):
        """Clamps each joint's target_angle to its configured min/max limits.

        Args:
            joints: Dict mapping joint name to ``Joint`` instance
                (typically ``self.hand_joints``); mutated in place. Note the
                lookup for limits is keyed against ``self.hand_joints``
                regardless of the ``joints`` argument passed in.

        Returns:
            The same ``joints`` dict, with target_angle clamped.
        """
        for name, joint in self.hand_joints.items():
            if joints[name].target_angle > joint.max_angle:
                joints[name].target_angle = joint.max_angle
                self.logger.warning(
                    f"Joint {name} target angle is greater than the max angle, setting to {joint.max_angle}"
                )
                # TODO logging
            if joints[name].target_angle < joint.min_angle:
                joints[name].target_angle = joint.min_angle
                self.logger.warning(
                    f"Joint {name} target angle is less than the min angle, setting to {joint.min_angle}"
                )
                # TODO logging
        return joints

    def _load_effort_ranges(self, robot_key: str):
        """Loads this robot's effort kind, unit and per-joint range.

        The numbers come from ``common/artus_protocol_robots.py``, which is
        generated from the same protocol definitions the firmware is built
        from. "Effort" is what the ``target_effort`` / ``feedback_effort``
        fields carry: joint torque [Nm] on Dex and Talos, force [N] on
        Scorpion. Nothing here converts effort to motor current; the
        firmware does that and enforces the current limits.

        Sets ``effort_kind`` / ``effort_unit``, each joint's ``max_effort`` /
        ``min_effort`` / ``default_effort``, and the robot-wide ``max_effort``
        (largest joint maximum), ``min_effort`` and ``default_effort``
        (smallest joint default).

        Args:
            robot_key: Key into ``ROBOT_EFFORT`` ('dex', 'talos', 'scorpion').

        Raises:
            ValueError: If the generated joint names do not match this
                model's ``joint_names`` (the two sources have drifted).
        """
        effort = ROBOT_EFFORT[robot_key]
        by_name = {joint["name"]: joint for joint in effort["joints"]}
        if set(by_name) != set(self.hand_joints):
            raise ValueError(
                f"{robot_key}: joints in artus_protocol_robots.py "
                f"{sorted(by_name)} do not match the model's {sorted(self.hand_joints)}"
            )
        self.effort_kind = effort["kind"]
        self.effort_unit = effort["unit"]
        for name, joint in self.hand_joints.items():
            joint.max_effort = by_name[name]["max"]
            joint.min_effort = 0.0
            joint.default_effort = by_name[name]["default"]
        self.max_effort = max(j.max_effort for j in self.hand_joints.values())
        self.min_effort = 0.0
        self.default_effort = min(j.default_effort for j in self.hand_joints.values())

    # v3.0.3 names of the robot-wide effort range, read and written through
    max_force = LegacyName("max_effort")
    min_force = LegacyName("min_effort")
    default_force = LegacyName("default_effort")

    def _load_speed_ranges(self, robot_key: str):
        """Loads this robot's speed unit and per-joint speed range.

        The numbers come from ``common/artus_protocol_robots.py``, generated
        from the same protocol definitions the firmware is built from: a
        joint's maximum is where one of its motors reaches its speed limit.

        Sets ``speed_unit``, each joint's ``max_velocity`` / ``min_velocity`` /
        ``default_velocity``, and the robot-wide ``max_velocity`` (largest
        joint maximum), ``min_velocity`` and ``default_velocity`` (smallest
        joint default).

        Args:
            robot_key: Key into ``ROBOT_SPEED`` ('dex', 'talos', 'scorpion').

        Raises:
            ValueError: If the generated joint names do not match this
                model's ``joint_names`` (the two sources have drifted).
        """
        speed = ROBOT_SPEED[robot_key]
        by_name = {joint["name"]: joint for joint in speed["joints"]}
        if set(by_name) != set(self.hand_joints):
            raise ValueError(
                f"{robot_key}: joints in artus_protocol_robots.py "
                f"{sorted(by_name)} do not match the model's {sorted(self.hand_joints)}"
            )
        self.speed_unit = speed["unit"]
        for name, joint in self.hand_joints.items():
            joint.max_velocity = by_name[name]["max"]
            joint.min_velocity = 0
            joint.default_velocity = by_name[name]["default"]
        self.max_velocity = max(j.max_velocity for j in self.hand_joints.values())
        self.min_velocity = 0
        self.default_velocity = min(
            j.default_velocity for j in self.hand_joints.values()
        )

    def _check_joint_effort(self, joints):
        """Clamps joint effort values to each joint's max_effort/min_effort.

        Note:
            Indexes ``joints`` positionally via ``joint.index``. The limits
            are set by ``_load_effort_ranges`` (Dex, Talos, Scorpion); on a
            model that never loaded them they are None and this cannot be
            used. Not called by the API today.

        Args:
            joints: Indexable collection of effort values, addressed by
                ``joint.index``; mutated in place.

        Returns:
            The same ``joints`` collection, with values clamped.
        """
        for joint in self.hand_joints.values():
            joints[joint.index] = min(joints[joint.index], joint.max_effort)
            # TODO logging
            joints[joint.index] = max(joints[joint.index], joint.min_effort)
            # TODO logging
        return joints

    def _check_joint_forces(self, joints):
        """Legacy alias of :meth:`_check_joint_effort`.

        .. deprecated::
            Use :meth:`_check_joint_effort` instead.
        """
        warnings.warn(
            "_check_joint_forces() is legacy; use _check_joint_effort()",
            DeprecationWarning,
            stacklevel=2,
        )
        return self._check_joint_effort(joints)

    def set_home_position(self):
        """Builds a joint command dict targeting each joint's default angle.

        Uses ``self.default_velocity`` (0 if not set by a subclass) as the
        velocity for every joint.

        Returns:
            Result of ``self.set_joint_targets`` for the generated command.
        """
        default_velocity = getattr(self, "default_velocity", 0)
        joints = {
            key: {
                "index": value.index,
                "target_angle": value.default_angle,
                "target_velocity": default_velocity,
            }
            for key, value in self.hand_joints.items()
        }
        return self.set_joint_targets(joints)

    def get_feedback_data(
        self, feedback_package: list, modbus_key: str = "feedback_position_start_reg"
    ):
        """Populates feedback fields in ``hand_joints`` from decoded data.

        Only named ``get_joint_angles`` for consistency with the v1 API.

        Args:
            feedback_package: Decoded feedback values. For
                ``ModbusMap().FINGERTIP_FEEDBACK_KEY`` this is a flat list of
                x/y/z triples per force sensor; otherwise it is indexed per
                joint via ``joint_data.index``.
            modbus_key: Which feedback field to populate -- a key from
                ``ModbusMap.modbus_reg_map``.

        Returns:
            The ``feedback_package`` passed in (allows reading control
            registers too), or None if a TypeError or other exception
            occurred while populating.
        """
        # TODO logging
        try:
            modbus_map = ModbusMap()
            if modbus_key == modbus_map.FINGERTIP_FEEDBACK_KEY:
                i = 0
                axes = modbus_map.FINGERTIP_AXIS_NAMES
                n_axes = modbus_map.FINGERTIP_AXES
                for value in self.force_sensors.values():
                    for j, name in enumerate(axes):
                        setattr(value["data"], name, feedback_package[i + j])
                    i += n_axes
            else:
                # normal loop through joint data and populate feedback fields
                for name, joint_data in self.hand_joints.items():
                    if modbus_key == "feedback_position_start_reg":
                        joint_data.feedback_angle = feedback_package[joint_data.index]
                    elif modbus_key in (
                        "feedback_effort_start_reg",
                        "feedback_force_start_reg",
                    ):
                        joint_data.feedback_effort = feedback_package[joint_data.index]
                    elif modbus_key == "feedback_temperature_start_reg":
                        joint_data.feedback_temperature = feedback_package[
                            joint_data.index
                        ]
                    elif modbus_key == "feedback_velocity_start_reg":
                        joint_data.feedback_velocity = feedback_package[
                            joint_data.index
                        ]

            # return feedback package no matter what -- ability to read control registers too
            return feedback_package
        except TypeError:
            # TODO logging
            return None
        except (IndexError, KeyError, AttributeError) as e:
            self.logger.error(f"Error getting joint angles: {e}")
            return None
