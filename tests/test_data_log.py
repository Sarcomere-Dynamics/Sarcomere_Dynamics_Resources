"""Tests for artusapi.data_log: column layout, CSV round trip, ArtusAPI hooks (no hardware)."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from artusapi.artusapi import ArtusAPI
from artusapi.common.background_writer import BackgroundWriter
from artusapi.common.modbus_map import ModbusMap
from artusapi.data_log import (
    DataLogger,
    LogLayout,
    data_files,
    load_data_log,
    quantity_units,
)
from artusapi.data_log.schema import (
    FEEDBACK_QUANTITIES,
    LEADING_COLUMNS,
    TARGET_QUANTITIES,
)
from artusapi.robot import Robot
from tests.mocks import build_api

ROBOT_TYPES = (
    "artus_lite",
    "artus_lite_plus",
    "artus_talos",
    "artus_scorpion",
    "artus_dex",
)
JOINT_QUANTITIES = ("temperature",)  # per-joint feedback beyond the target fields


def make_robot(robot_type: str, hand_type: str = "left"):
    return Robot(robot_type=robot_type, hand_type=hand_type).robot


class StepClock:
    """Clock that advances 1 ms on every read."""

    def __init__(self):
        self.now = 0

    def __call__(self) -> int:
        self.now += 1_000_000
        return self.now


class TestLayout(unittest.TestCase):
    """The columns generated from each robot model."""

    def test_every_robot_has_the_same_quantities(self):
        """Verifies each robot gets per-joint target/feedback columns, fingertips and hand values."""
        for robot_type in ROBOT_TYPES:
            with self.subTest(robot_type=robot_type):
                robot = make_robot(robot_type)
                layout = LogLayout(robot)
                joints = len(robot.joint_names)
                fingertip_axes = len(robot.force_sensors or {}) * 3
                per_joint = len(TARGET_QUANTITIES) * 2 + len(JOINT_QUANTITIES)
                self.assertEqual(
                    len(layout.columns), joints * per_joint + fingertip_axes + 2
                )
                names = layout.column_names
                self.assertEqual(len(names), len(set(names)))
                for joint in robot.joint_names:
                    for field in TARGET_QUANTITIES:
                        self.assertIn(f"target.{field}.{joint}", names)
                        self.assertIn(f"feedback.{field}.{joint}", names)
                    self.assertIn(f"feedback.temperature.{joint}", names)
                self.assertIn("feedback.voltage.hand", names)
                self.assertIn("feedback.avg_temperature.hand", names)

    def test_columns_carry_the_robot_units(self):
        """Verifies each column's unit is the unit of its quantity on that robot."""
        for robot_type in ROBOT_TYPES:
            with self.subTest(robot_type=robot_type):
                robot = make_robot(robot_type)
                units = quantity_units(robot)
                for column in LogLayout(robot).columns:
                    self.assertEqual(column.unit, units[column.quantity])
                    self.assertEqual(
                        column.name,
                        f"{column.source}.{column.quantity}.{column.channel}",
                    )

    def test_units_per_robot(self):
        """Verifies the robot-specific units: mm on Scorpion, Nm on Dex/Talos, N on Lite."""
        self.assertEqual(quantity_units(make_robot("artus_dex"))["effort"], "Nm")
        self.assertEqual(quantity_units(make_robot("artus_talos"))["effort"], "Nm")
        self.assertEqual(quantity_units(make_robot("artus_lite"))["effort"], "N")
        self.assertEqual(quantity_units(make_robot("artus_lite"))["velocity"], "deg/s")
        scorpion = quantity_units(make_robot("artus_scorpion"))
        self.assertEqual(
            (scorpion["position"], scorpion["velocity"], scorpion["effort"]),
            ("mm", "mm/s", "N"),
        )

    def test_fingertip_columns_only_with_sensors(self):
        """Verifies fingertip columns follow the robot's force sensors, x/y/z per sensor."""
        key = ModbusMap().FINGERTIP_FEEDBACK_KEY
        self.assertNotIn(key, LogLayout(make_robot("artus_dex")).feedback_blocks)
        talos = make_robot("artus_talos")
        layout = LogLayout(talos)
        first_sensor = next(iter(talos.force_sensors))
        block = layout.feedback_blocks[key]
        self.assertEqual(block.count, len(talos.force_sensors) * 3)
        self.assertEqual(
            layout.column_names[block.start : block.start + 3],
            [f"feedback.fingertip_force.{first_sensor}_{axis}" for axis in "xyz"],
        )

    def test_legacy_feedback_key_maps_to_effort(self):
        """Verifies the legacy force key lands in the effort columns."""
        layout = LogLayout(make_robot("artus_dex"))
        self.assertIs(
            layout.feedback_blocks["feedback_force_start_reg"],
            layout.feedback_blocks["feedback_effort_start_reg"],
        )

    def test_feedback_quantities_use_canonical_keys(self):
        """Verifies every quantity is keyed by a canonical ModbusMap key."""
        modbus_map = ModbusMap()
        for key in FEEDBACK_QUANTITIES:
            self.assertIn(key, modbus_map.modbus_reg_map)
            self.assertEqual(modbus_map.canonicalize_reg_key(key), key)


class TestDataLogger(unittest.TestCase):
    """The logger on its own, writing to a temporary directory."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.out = Path(self._tmp.name) / "session"

    def _logger(self, robot):
        return DataLogger(
            robot,
            output_dir=self.out,
            meta={"robot_type": "test"},
            flush_interval_s=0.01,
            clock=StepClock(),
        )

    def test_round_trip(self):
        """Verifies rows fill only their own columns and load back typed."""
        robot = make_robot("artus_talos")
        joints = robot.joint_names
        log = self._logger(robot)
        log.mark("episode_start")
        log.record(target_field="position", targets=[10, None, 30, 40, 50, 60])
        log.record(
            feedback_key="feedback_effort_start_reg",
            feedback=[0.5, 0.25, 0.0, 1.0, 2.0, 3.0],
        )
        log.record(
            target_field="velocity",
            targets=[100] * 6,
            feedback_key="feedback_velocity_start_reg",
            feedback=[-5, 0, 5, 0, 0, 0],
        )
        log.record(feedback_key="feedback_voltage_start_reg", feedback=[24.5])
        log.close()
        log.close()  # second close is a no-op

        schema, rows = load_data_log(self.out)
        self.assertEqual(schema["robot_type"], "test")
        self.assertEqual(
            [c["name"] for c in schema["columns"]], LogLayout(robot).column_names
        )
        self.assertEqual(list(schema["leading_columns"]), list(LEADING_COLUMNS))
        self.assertEqual([r["seq"] for r in rows], [0, 1, 2, 3, 4])
        self.assertEqual(rows[0]["event"], "episode_start")

        position = rows[1]
        self.assertEqual(position[f"target.position.{joints[0]}"], 10)
        self.assertIsNone(position[f"target.position.{joints[1]}"])
        self.assertIsNone(position[f"feedback.position.{joints[0]}"])

        self.assertEqual(rows[2][f"feedback.effort.{joints[1]}"], 0.25)
        self.assertEqual(rows[3][f"target.velocity.{joints[0]}"], 100)
        self.assertEqual(rows[3][f"feedback.velocity.{joints[0]}"], -5)
        self.assertEqual(rows[4]["feedback.voltage.hand"], 24.5)

        self.assertEqual(log.row_count, 5)
        times = [r["t_ns"] for r in rows]
        self.assertEqual(times, sorted(times))
        self.assertAlmostEqual(rows[1]["time_s"] - rows[0]["time_s"], 0.001)

    def test_header_without_rows(self):
        """Verifies a session with no data still has the header and schema."""
        log = self._logger(make_robot("artus_dex"))
        log.close()
        schema, rows = load_data_log(self.out / "data.csv")
        self.assertEqual(rows, [])
        self.assertEqual(schema["format_version"], 1)

    def test_non_data_blocks_are_ignored(self):
        """Verifies status, error and fault reads add no row."""
        log = self._logger(make_robot("artus_dex"))
        log.record(feedback_key="feedback_fault_reg", feedback=[0, 0, 0, 0, 0])
        log.record(feedback_key="feedback_actuator_error_reg", feedback=[0] * 18)
        log.close()
        _, rows = load_data_log(self.out)
        self.assertEqual(rows, [])

    def test_padding_value_is_dropped(self):
        """Verifies the int8 pad of an odd joint count does not spill into the next column."""
        robot = make_robot("artus_scorpion")
        log = self._logger(robot)
        log.record(feedback_key="feedback_position_start_reg", feedback=[25, 0])
        log.close()
        _, rows = load_data_log(self.out)
        self.assertEqual(rows[0]["feedback.position.gripper_joint"], 25)
        self.assertIsNone(rows[0]["feedback.velocity.gripper_joint"])

    def test_event_with_comma_survives(self):
        """Verifies event labels are CSV-quoted."""
        log = self._logger(make_robot("artus_scorpion"))
        log.mark('grasp, "cup"')
        log.close()
        _, rows = load_data_log(self.out)
        self.assertEqual(rows[0]["event"], 'grasp, "cup"')


class TestApiIntegration(unittest.TestCase):
    """ArtusAPI with the data log on, on a mocked bus."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.tmp = Path(self._tmp.name)

    def _api(self, robot_type="artus_dex", **kwargs):
        api, comm = build_api(
            robot_type=robot_type,
            hand_type="right",
            data_log=str(self.tmp),
            communication_frequency=1000,
            **kwargs,
        )
        return api, comm

    def _rows(self, api):
        with patch("artusapi.artusapi.signal.signal"):
            api.disconnect()
        sessions = list(self.tmp.iterdir())
        self.assertEqual(len(sessions), 1)
        return load_data_log(sessions[0])

    def test_off_by_default(self):
        """Verifies no data logger exists unless asked for."""
        api, _ = build_api()
        self.assertIsNone(api.data_log)

    def test_schema_describes_the_hand(self):
        """Verifies schema.json carries the robot, its joints and units."""
        api, _ = self._api()
        schema, _ = self._rows(api)
        self.assertEqual(schema["robot_type"], "artus_dex")
        self.assertEqual(schema["hand_type"], "right")
        self.assertEqual(
            schema["joint_names"], list(api._robot_handler.robot.joint_names)
        )
        self.assertEqual(schema["units"]["effort"], "Nm")

    def test_set_get_joint_effort_is_one_row(self):
        """Verifies an FC 0x17 call logs its targets and feedback on the same row."""
        api, comm = self._api()
        joints = api._robot_handler.robot.joint_names
        count = api._feedback_register_count("feedback_effort_start_reg")
        comm.send_receive_data.return_value = [0] * count
        api.set_get_joint_effort({joints[0]: {"target_effort": 0.4}})
        _, rows = self._rows(api)

        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertEqual(row[f"target.effort.{joints[0]}"], 0.4)
        self.assertEqual(row[f"feedback.effort.{joints[0]}"], 0.0)
        self.assertIsNone(row[f"target.position.{joints[0]}"])

    def test_set_joint_targets_logs_one_row_per_field(self):
        """Verifies each target field written is its own row."""
        api, _ = self._api()
        joint = api._robot_handler.robot.joint_names[0]
        api.set_joint_targets(
            {joint: {"target_angle": 4, "target_velocity": 10, "target_effort": 1}}
        )
        _, rows = self._rows(api)

        filled = [
            {
                name.split(".")[1]
                for name, v in row.items()
                if "." in name and v is not None
            }
            for row in rows
        ]
        self.assertEqual(filled, [{"position"}, {"velocity"}, {"effort"}])
        self.assertEqual(rows[0][f"target.position.{joint}"], 4)
        self.assertEqual(rows[1][f"target.velocity.{joint}"], 10)
        self.assertEqual(rows[2][f"target.effort.{joint}"], 1)

    def test_unacknowledged_write_is_not_logged(self):
        """Verifies targets the client failed to deliver stay out of the log."""
        api, comm = self._api()
        comm.send_data.return_value = False
        joint = api._robot_handler.robot.joint_names[0]
        api.set_joint_targets({joint: {"target_angle": 4}})
        _, rows = self._rows(api)
        self.assertEqual(rows, [])

    def test_feedback_reads_and_marks(self):
        """Verifies each named getter fills its own quantity, between marks."""
        api, comm = self._api(robot_type="artus_talos")
        robot = api._robot_handler.robot

        def reply(amount_dat, start):
            return [0] * amount_dat

        comm.receive_data.side_effect = reply
        api.data_log.mark("start")
        api.get_joint_angles()
        api.get_joint_temperatures()
        api.get_fingertip_forces()
        api.get_voltage()
        api.get_fault_report()  # not data: no row
        api.data_log.mark("end")
        _, rows = self._rows(api)

        self.assertEqual(
            [r["event"] for r in rows], ["start", None, None, None, None, "end"]
        )
        joint = robot.joint_names[0]
        sensor = next(iter(robot.force_sensors))
        self.assertEqual(rows[1][f"feedback.position.{joint}"], 0)
        self.assertEqual(rows[2][f"feedback.temperature.{joint}"], 0)
        self.assertEqual(rows[3][f"feedback.fingertip_force.{sensor}_z"], 0.0)
        self.assertEqual(rows[4]["feedback.voltage.hand"], 0.0)


class TestSizeCap(unittest.TestCase):
    """Rotation once a file reaches its size cap."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)

    def _write(self, lines, **kwargs):
        writer = BackgroundWriter(
            self.dir / "log.txt",
            format_item=lambda line: line + "\n",
            thread_name="test-writer",
            header="h\n",
            flush_interval_s=60,
            **kwargs,
        )
        for line in lines:
            writer.push(line)
        writer.close()

    def _read(self, name):
        return (self.dir / name).read_text().splitlines()

    def test_no_cap_keeps_everything(self):
        """Verifies a writer without a cap never rotates."""
        self._write([f"{i:04d}" for i in range(100)])
        self.assertEqual(len(self._read("log.txt")), 101)
        self.assertFalse((self.dir / "log.1.txt").exists())

    def test_rotation_overwrites_the_oldest_file(self):
        """Verifies each file stays under the cap and only backup_count older files are kept."""
        # header 2 bytes + 5 bytes per line: 3 lines fill a 17-byte file
        self._write([f"{i:04d}" for i in range(10)], max_bytes=17, backup_count=2)
        self.assertEqual(self._read("log.txt"), ["h", "0009"])
        self.assertEqual(self._read("log.1.txt"), ["h", "0006", "0007", "0008"])
        self.assertEqual(self._read("log.2.txt"), ["h", "0003", "0004", "0005"])
        self.assertFalse((self.dir / "log.3.txt").exists())
        for name in ("log.txt", "log.1.txt", "log.2.txt"):
            self.assertLessEqual((self.dir / name).stat().st_size, 17)

    def test_no_backups_truncates_in_place(self):
        """Verifies backup_count=0 starts the same file over."""
        self._write([f"{i:04d}" for i in range(10)], max_bytes=17, backup_count=0)
        self.assertEqual(self._read("log.txt"), ["h", "0009"])
        self.assertFalse((self.dir / "log.1.txt").exists())

    def test_item_larger_than_the_cap_is_still_written(self):
        """Verifies an oversized item lands alone in a file instead of looping."""
        self._write(["x" * 50, "y" * 50], max_bytes=10, backup_count=1)
        self.assertEqual(self._read("log.1.txt"), ["h", "x" * 50])
        self.assertEqual(self._read("log.txt"), ["h", "y" * 50])

    def test_invalid_settings(self):
        """Verifies a non-positive cap and a negative backup count are refused."""
        with self.assertRaises(ValueError):
            self._write([], max_bytes=0)
        with self.assertRaises(ValueError):
            self._write([], max_bytes=10, backup_count=-1)
        with self.assertRaises(ValueError):
            DataLogger(make_robot("artus_scorpion"), self.dir / "s", max_size_mb=0)

    def test_data_log_loads_across_rotated_files(self):
        """Verifies load_data_log reads the kept files oldest first, each with its header."""
        robot = make_robot("artus_scorpion")
        out = self.dir / "session"
        # room for a few rows per file; a Scorpion row is about 60 bytes
        log = DataLogger(
            robot,
            output_dir=out,
            clock=StepClock(),
            flush_interval_s=60,
            max_size_mb=0.0006,
            backup_count=2,
        )
        for i in range(50):
            log.record(feedback_key="feedback_position_start_reg", feedback=[i, 0])
        log.close()

        files = data_files(out)
        self.assertEqual(
            [f.name for f in files], ["data.2.csv", "data.1.csv", "data.csv"]
        )
        schema, rows = load_data_log(out)
        self.assertEqual(schema["max_size_mb"], 0.0006)
        seqs = [r["seq"] for r in rows]
        self.assertEqual(seqs, list(range(seqs[0], 50)))  # newest kept, in order
        self.assertGreater(seqs[0], 0)  # the oldest rows were overwritten
        self.assertEqual(rows[-1]["feedback.position.gripper_joint"], 49)

    def test_api_takes_the_cap_from_the_config(self):
        """Verifies data_log.max_size_mb and backup_count in the YAML reach the logger."""
        section = SimpleNamespace(
            enabled=True, output_dir=str(self.dir), max_size_mb=None, backup_count=3
        )
        api, _ = build_api(robot_type="artus_scorpion")
        api.config.config.data_log = section
        with patch("artusapi.artusapi.DataLogger") as logger_cls:
            api._create_data_logger(None)
        kwargs = logger_cls.call_args.kwargs
        self.assertIsNone(kwargs["max_size_mb"])
        self.assertEqual(kwargs["backup_count"], 3)


class TestLogSwitch(unittest.TestCase):
    """How the config section and the constructor argument combine."""

    def test_section_and_override(self):
        section = SimpleNamespace(enabled=True, output_dir="from_cfg")
        self.assertEqual(ArtusAPI._log_switch(None, None), (False, None))
        self.assertEqual(ArtusAPI._log_switch(section, None), (True, "from_cfg"))
        self.assertEqual(ArtusAPI._log_switch(section, False), (False, "from_cfg"))
        self.assertEqual(ArtusAPI._log_switch(None, True), (True, None))
        self.assertEqual(
            ArtusAPI._log_switch(section, "elsewhere"), (True, "elsewhere")
        )


if __name__ == "__main__":
    unittest.main()
