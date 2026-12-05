"""Unit tests for ArtusAPI.commands.command_handler.CommandHandler (no hardware)."""

import logging
import struct
import unittest
import warnings
from types import SimpleNamespace

from artusapi.commands.command_handler import CommandHandler


class TestNewCommands(unittest.TestCase):
    """Verifies CommandHandler command serialization and feedback decoding."""

    def setUp(self):
        """Creates a 16-joint CommandHandler instance for each test."""
        self.nc = CommandHandler(num_joints=16, logger=logging.getLogger("test_nc"))

    def test_get_robot_start_command(self):
        """Verifies the start command is packed as [start_command, control_type]."""
        cmd = self.nc.get_robot_start_command(control_type=3)
        self.assertEqual(cmd, [self.nc.command_dict["start_command"], 3])

    def test_get_sleep_command(self):
        """Verifies the sleep command is a single-element list."""
        self.assertEqual(
            self.nc.get_sleep_command(), [self.nc.command_dict["sleep_command"]]
        )

    def test_get_clear_errors_command(self):
        """Verifies the clear-errors command payload and its 0x1A opcode."""
        # Single-byte payload mirroring get_sleep_command - firmware maps the
        # 0x1A value through Actuator_event_e -> ACTUATOR_EVENT_CLEAR_ERRORS.
        self.assertEqual(
            self.nc.get_clear_errors_command(),
            [self.nc.command_dict["clear_errors_command"]],
        )
        self.assertEqual(self.nc.command_dict["clear_errors_command"], 0x1A)

    def test_get_estop_command(self):
        """Verifies the ESTOP command payload and its 0x18 opcode."""
        self.assertEqual(self.nc.get_estop_command(), [0x18])

    def test_get_calibration_command(self):
        """Verifies the calibration command is a single-element list."""
        self.assertEqual(
            self.nc.get_calibration_command(),
            [self.nc.command_dict["calibrate_command"]],
        )

    def test_get_firmware_command(self):
        """Verifies the firmware command is packed as [firmware_update_command, value]."""
        self.assertEqual(
            self.nc.get_firmware_command(2),
            [self.nc.command_dict["firmware_update_command"], 2],
        )

    def test_get_reset_command(self):
        """Verifies the reset command is packed as [reset_command, joint_count]."""
        self.assertEqual(
            self.nc.get_reset_command(4), [self.nc.command_dict["reset_command"], 4]
        )

    def test_get_target_position_single_joint(self):
        """Verifies a single joint's target angle is packed into the high byte of one register."""
        j = SimpleNamespace(target_angle=45)
        hand = {"thumb_spread": j}
        out = self.nc.get_target_position_command(hand)
        self.assertEqual(out[0], self.nc.modbus_reg_map["target_position_start_reg"])
        self.assertEqual(len(out), 2)
        self.assertEqual(out[1], (45 << 8) | 0)

    def test_get_target_position_two_joints(self):
        """Verifies two joints' target angles are packed into the high and low bytes of one register."""
        a = SimpleNamespace(target_angle=30)
        b = SimpleNamespace(target_angle=60)
        hand = {"j0": a, "j1": b}
        out = self.nc.get_target_position_command(hand)
        self.assertEqual(out[1], (30 << 8) | 60)

    def test_decode_slave_id_reg(self):
        """Verifies the slave ID register is decoded as its low byte."""
        raw = self.nc.get_decoded_feedback_data(0x00AB, modbus_key="slave_id_reg")
        self.assertEqual(raw, [0xAB & 0xFF])

    def test_decode_feedback_register_int(self):
        """Verifies a generic feedback register is decoded as a signed 16-bit int."""
        raw = self.nc.get_decoded_feedback_data(0xFF09, modbus_key="feedback_register")
        self.assertEqual(raw, [((0xFF09 + 2**15) % 2**16 - 2**15)])

    def test_decode_signed_16b_list(self):
        """Verifies a list of feedback registers is decoded element-wise as signed 16-bit ints."""
        data = [0x0001, 0xFFFF]
        raw = self.nc.get_decoded_feedback_data(
            data, modbus_key="feedback_velocity_start_reg"
        )
        self.assertEqual(raw[0], 1)
        self.assertEqual(raw[1], -1)

    def test_decode_float_feedback(self):
        """Verifies a two-register pair is decoded as an IEEE 754 float."""
        f = 1.25
        b = struct.pack("<f", f)
        w0 = struct.unpack("<H", b[0:2])[0]
        w1 = struct.unpack("<H", b[2:4])[0]
        out = self.nc.get_decoded_feedback_data(
            [w0, w1], modbus_key="feedback_effort_start_reg"
        )
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0], 1.25, places=5)

    def test_decode_position_8b_packed(self):
        """Verifies packed position registers are decoded into one value per joint (two joints per register)."""
        nc4 = CommandHandler(num_joints=4, logger=self.nc.logger)
        regs = [(5 << 8) | 6, (7 << 8) | 8]
        out = nc4.get_decoded_feedback_data(
            regs, modbus_key="feedback_position_start_reg"
        )
        self.assertEqual(len(out), 4)
        self.assertEqual(out, [5, 6, 7, 8])

    def test_get_target_velocity_command(self):
        """Verifies the target velocity command starts at the correct register and includes the value."""
        j = SimpleNamespace(target_velocity=100)
        hand = {"thumb_spread": j}
        out = self.nc.get_target_velocity_command(hand)
        self.assertEqual(out[0], self.nc.modbus_reg_map["target_velocity_start_reg"])
        self.assertIn(100, out)

    def test_get_target_effort_command_nonzero(self):
        """Verifies the target effort command starts at the correct register and packs a float payload."""
        j = SimpleNamespace(target_effort=2.5)
        hand = {"thumb_spread": j}
        out = self.nc.get_target_effort_command(hand)
        self.assertEqual(out[0], self.nc.modbus_reg_map["target_effort_start_reg"])
        self.assertGreater(len(out), 2)

    def test_get_target_force_command_is_legacy_alias(self):
        """Verifies get_target_force_command still packs effort and warns as legacy."""
        j = SimpleNamespace(target_effort=2.5)
        expected = self.nc.get_target_effort_command({"thumb_spread": j})
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            out = self.nc.get_target_force_command({"thumb_spread": j})
        self.assertEqual(out, expected)
        self.assertTrue(any(issubclass(w.category, DeprecationWarning) for w in caught))

    def test_fc17_feedback_word_counts(self):
        """Verifies register counts used by FC 0x17 set_get pairings for 16 joints."""
        # position/temp: 0.5 words/joint -> 8; velocity: 1 -> 16; force: 2 -> 32
        m = self.nc.data_type_multiplier_map
        n = self.nc.num_joints
        import math

        self.assertEqual(math.ceil(m["feedback_position_start_reg"] * n), 8)
        self.assertEqual(math.ceil(m["feedback_velocity_start_reg"] * n), 16)
        self.assertEqual(math.ceil(m["feedback_effort_start_reg"] * n), 32)

    def test_update_config_command(self):
        """Verifies the update-config command payload and its 0x44 opcode."""
        self.assertEqual(
            self.nc.update_config_command(1),
            [self.nc.command_dict["update_config_command"], 1],
        )
        self.assertEqual(self.nc.command_dict["update_config_command"], 0x44)

    def test_update_config_len_command(self):
        """Verifies the update-config-length command prefixes the packed registers with a string length."""
        # "AB" -> one packed register 0x4142
        regs = [0x4142]
        out = self.nc.update_config_len_command(regs, "AB")
        self.assertEqual(out, [2, 0x4142])


if __name__ == "__main__":
    unittest.main()
