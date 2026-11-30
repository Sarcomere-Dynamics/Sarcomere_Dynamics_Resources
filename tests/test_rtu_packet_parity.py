"""Packet tests for the pymodbus ModbusRTU transport (no hardware).

Two layers of verification:

1. Call-level: ModbusRTU hands the expected function, register address and
   payload values to pymodbus for every CommandType and for reads.

2. Wire-level: the raw RTU frame pymodbus builds for each operation is
   byte-identical to a frame assembled here by hand (slave, function code,
   address, values, CRC), so the bytes on the bus are pinned independently
   of the library.

These began as parity tests against the minimalmodbus transport that
pymodbus replaced. That transport has been deleted, so the wire-level check
now compares against hand-built frames instead.
"""

import unittest
from unittest.mock import MagicMock, patch

from pymodbus.framer.rtu import FramerRTU
from pymodbus.pdu import DecodePDU
from pymodbus.pdu.register_message import (
    ReadHoldingRegistersRequest,
    WriteMultipleRegistersRequest,
    WriteSingleRegisterRequest,
)

from artusapi.common.modbus_map import CommandType

SLAVE_ID = 5

# (name, data list as produced by CommandHandler, CommandType)
SEND_CASES = [
    ("setup_two_values", [0x0B, 0x03], CommandType.SETUP_COMMANDS.value),
    ("setup_single_value", [0x0F], CommandType.SETUP_COMMANDS.value),
    ("target_positions", [1, 0x1E3C, 0x2D00, 0x7F80], CommandType.TARGET_COMMAND.value),
    (
        "target_forces",
        [50, 0x0000, 0x3FA0, 0x0000, 0x4020],
        CommandType.TARGET_COMMAND.value,
    ),
    ("target_velocities", [150, 100, 200, 0x7FFF], CommandType.TARGET_COMMAND.value),
    ("firmware", [0x11, 0xFF], CommandType.FIRMWARE_COMMAND.value),
]

# (name, [start_register, count])
RECEIVE_CASES = [
    ("feedback_register", [200, 1]),
    ("feedback_positions", [201, 10]),
]


def expected_library_call(data, command):
    """The (kind, address, payload) every backend must pass to its Modbus library."""
    if command == CommandType.SETUP_COMMANDS.value:
        if len(data) != 1:
            value = ((int(data[1]) & 0xFF) << 8) | (int(data[0]) & 0xFF)
        else:
            value = data[0]
        return ("write_single", 0, value)
    if command == CommandType.TARGET_COMMAND.value:
        return ("write_multiple", data[0], list(data[1:]))
    if command == CommandType.FIRMWARE_COMMAND.value:
        return ("write_multiple", 0, list(data))
    raise ValueError(command)


def build_pymodbus_frame(kind, address, payload, count=None):
    """Raw RTU frame pymodbus would put on the wire for this operation."""
    framer = FramerRTU(DecodePDU(False))
    if kind == "write_single":
        pdu = WriteSingleRegisterRequest(
            address=address, registers=[payload], dev_id=SLAVE_ID, transaction_id=0
        )
    elif kind == "write_multiple":
        pdu = WriteMultipleRegistersRequest(
            address=address, registers=payload, dev_id=SLAVE_ID, transaction_id=0
        )
    elif kind == "read_holding":
        pdu = ReadHoldingRegistersRequest(
            address=address, count=count, dev_id=SLAVE_ID, transaction_id=0
        )
    else:
        raise ValueError(kind)
    return framer.buildFrame(pdu)


class PymodbusCallCapture:
    """Run ModbusRTU against a mocked pymodbus serial client."""

    def __init__(self):
        """Builds ModbusRTU with its pymodbus serial client mocked out."""
        from artusapi.communication.ModbusRTU.modbus_rtu import ModbusRTU

        self.client = MagicMock()
        self.client.connect.return_value = True
        ok = MagicMock()
        ok.isError.return_value = False
        self.client.write_register.return_value = ok
        self.client.write_registers.return_value = ok
        with patch(
            "artusapi.communication.ModbusRTU.modbus_rtu.LowLatencySerialClient",
            return_value=self.client,
        ):
            self.rtu = ModbusRTU(
                port="MOCK",
                baudrate=115200,
                timeout=0.2,
                logger=None,
                slave_address=SLAVE_ID,
            )
            self.rtu.open()

    def send(self, data, command):
        """Sends data through the RTU backend and captures the resulting library call.

        Args:
            data: Command payload as produced by CommandHandler.
            command: CommandType value identifying the operation.

        Returns:
            A (kind, address, payload) tuple describing the pymodbus call made.
        """
        self.client.reset_mock()
        self.rtu.send(data, command, max_retries=1)
        if self.client.write_register.called:
            args, kwargs = self.client.write_register.call_args
            self.assert_slave(kwargs)
            return ("write_single", args[0], args[1])
        args, kwargs = self.client.write_registers.call_args
        self.assert_slave(kwargs)
        return ("write_multiple", args[0], list(args[1]))

    def receive(self, data, return_value):
        """Reads data through the RTU backend and captures the resulting library call.

        Args:
            data: [start_register, count] pair describing the read.
            return_value: Value(s) the mocked client should return.

        Returns:
            A tuple of ((kind, address, count), decoded return value).
        """
        self.client.reset_mock()
        result = MagicMock()
        result.isError.return_value = False
        result.registers = (
            return_value if isinstance(return_value, list) else [return_value]
        )
        self.client.read_holding_registers.return_value = result
        ret = self.rtu.receive(data, max_retries=1)
        args, kwargs = self.client.read_holding_registers.call_args
        self.assert_slave(kwargs)
        return ("read_holding", args[0], kwargs["count"]), ret

    @staticmethod
    def assert_slave(kwargs):
        """Asserts the call was addressed to the expected slave/device ID.

        Args:
            kwargs: Keyword arguments captured from the mocked client call.
        """
        assert kwargs.get("device_id") == SLAVE_ID, f"missing/wrong device_id: {kwargs}"


class TestPymodbusImplCalls(unittest.TestCase):
    """The new pymodbus backend issues the same library calls."""

    def setUp(self):
        """Creates a PymodbusCallCapture for each test."""
        self.capture = PymodbusCallCapture()

    def test_send_cases(self):
        """Verifies each SEND_CASES entry produces the expected pymodbus library call."""
        for name, data, command in SEND_CASES:
            with self.subTest(name=name):
                self.assertEqual(
                    self.capture.send(data, command),
                    expected_library_call(data, command),
                )

    def test_receive_single_register_returns_int(self):
        """Verifies reading a single register returns an int via pymodbus."""
        call, ret = self.capture.receive([200, 1], return_value=0x0506)
        self.assertEqual(call, ("read_holding", 200, 1))
        self.assertEqual(ret, 0x0506)

    def test_receive_multiple_registers_returns_list(self):
        """Verifies reading multiple registers returns a list via pymodbus."""
        call, ret = self.capture.receive([201, 10], return_value=list(range(10)))
        self.assertEqual(call, ("read_holding", 201, 10))
        self.assertEqual(ret, list(range(10)))

    def test_config_command(self):
        """Verifies CONFIG_COMMAND, added after the minimalmodbus migration, issues a write_multiple call."""
        # CONFIG_COMMAND has no minimalmodbus-era baseline (added after the
        # migration, for onboard WiFi config writes) - not part of SEND_CASES.
        call = self.capture.send([2, 0x4142, 0x4300], CommandType.CONFIG_COMMAND.value)
        self.assertEqual(call, ("write_multiple", 0, [2, 0x4142, 0x4300]))


def crc16(data: bytes) -> bytes:
    """Modbus RTU CRC-16 (polynomial 0xA001), low byte first."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return bytes((crc & 0xFF, crc >> 8))


def build_reference_frame(kind, address, payload, count=None):
    """Raw RTU frame for this operation, assembled by hand from the Modbus spec."""
    if kind == "write_single":
        body = bytes([SLAVE_ID, 0x06]) + address.to_bytes(2, "big")
        body += (payload & 0xFFFF).to_bytes(2, "big")
    elif kind == "write_multiple":
        body = bytes([SLAVE_ID, 0x10]) + address.to_bytes(2, "big")
        body += len(payload).to_bytes(2, "big") + bytes([2 * len(payload)])
        body += b"".join((v & 0xFFFF).to_bytes(2, "big") for v in payload)
    elif kind == "read_holding":
        body = bytes([SLAVE_ID, 0x03]) + address.to_bytes(2, "big")
        body += count.to_bytes(2, "big")
    else:
        raise ValueError(kind)
    return body + crc16(body)


class TestWireFrames(unittest.TestCase):
    """The bytes pymodbus puts on the bus match hand-built Modbus RTU frames."""

    def test_crc_reference_vector(self):
        """Verifies the local CRC against the worked example in the Modbus serial-line spec."""
        # Modbus over Serial Line V1.02, section 6.2.2: 02 07 -> CRC 0x1241, sent 41 12
        self.assertEqual(crc16(bytes([0x02, 0x07])), bytes([0x41, 0x12]))

    def test_send_frames_match(self):
        """Verifies the frame for the call ModbusRTU makes matches the hand-built frame, for every SEND_CASES entry."""
        capture = PymodbusCallCapture()
        for name, data, command in SEND_CASES:
            with self.subTest(name=name):
                kind, address, payload = capture.send(data, command)
                self.assertEqual(
                    build_pymodbus_frame(kind, address, payload),
                    build_reference_frame(kind, address, payload),
                )

    def test_read_frames_match(self):
        """Verifies the frame for the read ModbusRTU makes matches the hand-built frame, for every RECEIVE_CASES entry."""
        capture = PymodbusCallCapture()
        for name, data in RECEIVE_CASES:
            with self.subTest(name=name):
                (kind, address, count), _ = capture.receive(data, [0] * data[1])
                self.assertEqual(
                    build_pymodbus_frame(kind, address, None, count=count),
                    build_reference_frame(kind, address, None, count=count),
                )


if __name__ == "__main__":
    unittest.main()
