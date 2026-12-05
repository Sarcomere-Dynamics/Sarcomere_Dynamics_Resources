# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

"""Column layout of the data log, generated from the connected robot model.

Every data column is named ``<source>.<quantity>.<channel>``:

- ``source``: ``target`` (what was sent to the hand) or ``feedback`` (what
  the hand reported).
- ``quantity``: ``position``, ``velocity``, ``effort``, ``temperature``,
  ``fingertip_force``, ``voltage`` or ``avg_temperature``.
- ``channel``: the joint name for per-joint quantities,
  ``<sensor>_<axis>`` for fingertip forces, ``hand`` for whole-hand values.

The quantities and their order are the same on every robot; only the
channels differ. So ``feedback.effort.*`` selects every joint's effort on a
Dex, a Talos or a Lite alike.
"""

from dataclasses import dataclass

from ..commands.command_handler import CommandHandler
from ..common.modbus_map import ModbusMap

TARGET_SOURCE = "target"
FEEDBACK_SOURCE = "feedback"
HAND_CHANNEL = "hand"

# Target fields, in register order: position, velocity, effort. The same
# names are the quantities of the matching feedback blocks.
TARGET_QUANTITIES = tuple(
    dict.fromkeys(
        field for field, _attr in CommandHandler.target_field_by_feedback_key.values()
    )
)

# Feedback block (canonical ModbusMap key) -> the quantity its values are.
# Whether a block gets one column per joint, per fingertip axis or one for
# the whole hand follows from ModbusMap (SCALAR_FEEDBACK_KEYS,
# FINGERTIP_FEEDBACK_KEY).
FEEDBACK_QUANTITIES = {
    **{
        key: field
        for key, (field, _attr) in CommandHandler.target_field_by_feedback_key.items()
        if key not in ModbusMap().LEGACY_REG_ALIASES
    },
    "feedback_temperature_start_reg": "temperature",
    "feedback_force_sensor_start_reg": "fingertip_force",
    "feedback_voltage_start_reg": "voltage",
    "feedback_avg_temperature_start_reg": "avg_temperature",
}

# Units that are the same on every robot. The robot-specific ones come from
# the model: position_unit, speed_unit, effort_unit.
FIXED_UNITS = {
    "temperature": "degC",
    "fingertip_force": "N",
    "voltage": "V",
    "avg_temperature": "degC",
}

# Columns that lead every row, before the data columns.
LEADING_COLUMNS = {
    "seq": "Row number within the session.",
    "t_ns": "time.perf_counter_ns() when the transaction had finished: the "
    "write was acknowledged, or the reply was decoded. Same clock as the "
    "timing log, so the two can be joined.",
    "time_s": "Seconds since the session started.",
    "event": "Label passed to DataLogger.mark(); empty on data rows.",
}


def quantity_units(robot) -> dict[str, str]:
    """Unit of each logged quantity on *robot*.

    Args:
        robot: A robot model (``ArtusBase`` subclass).

    Returns:
        Dict keyed by quantity name, e.g. ``{'position': 'deg', 'effort':
        'Nm', ...}``.
    """
    return {
        "position": robot.position_unit,
        "velocity": robot.speed_unit,
        "effort": robot.effort_unit,
        **FIXED_UNITS,
    }


@dataclass(frozen=True)
class Column:
    """One data column of the log.

    Attributes:
        name: ``<source>.<quantity>.<channel>``.
        source: ``target`` or ``feedback``.
        quantity: What the value is (``position``, ``effort``, ...).
        channel: Joint name, ``<sensor>_<axis>`` or ``hand``.
        unit: Unit of the value on this robot.
    """

    name: str
    source: str
    quantity: str
    channel: str
    unit: str


@dataclass(frozen=True)
class Block:
    """A run of consecutive columns filled from one list of values.

    Attributes:
        start: Index of the first column, counting data columns only.
        count: Number of columns. Values past it are dropped (a packed
            int8 read of an odd joint count carries one padding value).
    """

    start: int
    count: int


class LogLayout:
    """The data columns for one robot, and where each value list lands.

    Attributes:
        columns: Every data column, in file order.
        target_blocks: Target field (``position``, ...) -> its ``Block``.
        feedback_blocks: Feedback ModbusMap key -> its ``Block``. Legacy
            key aliases map to the same block. Blocks the robot does not
            have (fingertip forces without sensors) are absent.
    """

    def __init__(self, robot):
        """Builds the layout from the robot model.

        Args:
            robot: A robot model (``ArtusBase`` subclass).
        """
        modbus_map = ModbusMap()
        units = quantity_units(robot)
        self.columns: list[Column] = []
        self.target_blocks: dict[str, Block] = {}
        self.feedback_blocks: dict[str, Block] = {}

        for field in TARGET_QUANTITIES:
            self.target_blocks[field] = self._add(
                TARGET_SOURCE, field, robot.joint_names, units[field]
            )
        for key, quantity in FEEDBACK_QUANTITIES.items():
            channels = self._channels(key, robot, modbus_map)
            if channels:
                self.feedback_blocks[key] = self._add(
                    FEEDBACK_SOURCE, quantity, channels, units[quantity]
                )
        for alias, key in modbus_map.LEGACY_REG_ALIASES.items():
            if key in self.feedback_blocks:
                self.feedback_blocks[alias] = self.feedback_blocks[key]

    @property
    def column_names(self) -> list[str]:
        """Names of the data columns, in file order."""
        return [column.name for column in self.columns]

    @staticmethod
    def _channels(key: str, robot, modbus_map: ModbusMap) -> list[str]:
        """Channel names of one feedback block, in the order the values arrive."""
        if key in modbus_map.SCALAR_FEEDBACK_KEYS:
            return [HAND_CHANNEL]
        if key == modbus_map.FINGERTIP_FEEDBACK_KEY:
            return [
                f"{sensor}_{axis}"
                for sensor in (robot.force_sensors or {})
                for axis in modbus_map.FINGERTIP_AXIS_NAMES
            ]
        return list(robot.joint_names)

    def _add(self, source: str, quantity: str, channels: list[str], unit) -> Block:
        """Appends one column per channel and returns the block they form."""
        block = Block(start=len(self.columns), count=len(channels))
        self.columns.extend(
            Column(
                name=f"{source}.{quantity}.{channel}",
                source=source,
                quantity=quantity,
                channel=channel,
                unit=unit,
            )
            for channel in channels
        )
        return block
