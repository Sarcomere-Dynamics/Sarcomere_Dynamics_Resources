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
import time

from tqdm import tqdm

from ..common.modbus_map import ActuatorState, CommandType, ModbusMap, TrajectoryReturn
from .ModbusRTU.modbus_rtu import ModbusRTU
from .ModbusTCP.modbus_tcp import ModbusTCP


class CommunicationHandler:
    """Transport-agnostic wrapper used by ArtusAPI to talk to an ARTUS hand.

    Selects and owns a concrete communicator (ModbusRTU or ModbusTCP) based on
    `communication_method` and exposes a uniform send/receive/state-polling
    interface on top of it.

    Attributes:
        port: Serial device path (ModbusRTU) or `host`/`host:tcp_port`
            string (ModbusTCP).
        baudrate: Serial baud rate, used only for ModbusRTU.
        logger: Logger instance used for status and error messages.
        slave_address: Modbus slave/unit address of the target hand.
        communication_method: Either "ModbusRTU" or "ModbusTCP".
        communicator: The underlying transport instance (ModbusRTU or
            ModbusTCP) created by `_setup_communication`.
        ntrips: Running count of state-polling round trips performed by
            `wait_for_ready`.
    """

    def __init__(
        self,
        port: str,
        baudrate=115200,
        logger=None,
        slave_address=1,
        communication_method="ModbusRTU",
    ):
        """Initializes the communication wrapper and constructs the transport.

        Args:
            port: Serial device for ModbusRTU (e.g. '/dev/ttyUSB0'), or
                'host' / 'host:tcp_port' for ModbusTCP (e.g.
                '192.168.2.8:502').
            baudrate: Serial baud rate, used only for ModbusRTU.
            logger: Logger to use; a module-level logger is created if None.
            slave_address: Modbus slave/unit address of the target hand.
            communication_method: Transport to construct, either
                "ModbusRTU" or "ModbusTCP".
        """
        self.port = port
        self.baudrate = baudrate
        self.logger = logger
        self.slave_address = slave_address
        self.communication_method = communication_method
        if not logger:
            self.logger = logging.getLogger(__name__)
        else:
            self.logger = logger

        self._setup_communication()

        self.ntrips = 0

        # Optional artusapi.debug.TimingRecorder; None keeps the bus calls untimed.
        self.timing = None
        self._reg_names = {v: k for k, v in ModbusMap().modbus_reg_map.items()}

    def _setup_communication(self):
        """Instantiates the concrete communicator for `communication_method`.

        Raises:
            ValueError: If `communication_method` is not "ModbusRTU" or
                "ModbusTCP".
        """
        match self.communication_method:
            case "ModbusRTU":
                self.communication_client = ModbusRTU(
                    port=self.port,
                    baudrate=int(self.baudrate) if self.baudrate else 115200,
                    slave_address=self.slave_address,
                    timeout=0.2,
                    logger=self.logger,
                )
            case "ModbusTCP":
                host, _, tcp_port = str(self.port).partition(":")
                # 0.5s: first connect after idle needs firmware-side ARP resolution; 0.2s flakes
                self.communication_client = ModbusTCP(
                    host=host,
                    port=int(tcp_port) if tcp_port else 502,
                    slave_address=self.slave_address,
                    timeout=0.5,
                    logger=self.logger,
                )
            case _:
                raise ValueError(
                    f"Unknown communication method: {self.communication_method}"
                )

    def open_connection(self):
        """Opens the underlying transport connection."""
        self.communication_client.open()

    def send_data(
        self, data: list, command_type: int = CommandType.SETUP_COMMANDS.value
    ):
        """Sends a list of 16-bit register values to the hand.

        Args:
            data: Register values to write. Interpretation depends on
                `command_type` (see `CommandType` in ModbusMap).
            command_type: CommandType enum value selecting which Modbus
                write operation the underlying transport should perform.
        """
        if self.timing is None:
            return self.communication_client.send(data, command_type)

        if command_type == CommandType.TARGET_COMMAND.value:
            write_start, write_values = data[0], data[1:]
        else:
            write_start, write_values = 0, data
        return self._timed_call(
            self.communication_client.send,
            (data, command_type),
            op="write",
            write_start=write_start,
            write_values=write_values,
        )

    def receive_data(
        self,
        amount_dat: int = 1,
        start: int = ModbusMap().modbus_reg_map["feedback_register"],
    ):  # default is receive robot state
        """Reads holding registers from the hand.

        Args:
            amount_dat: Number of consecutive registers to read.
            start: Starting register address. Defaults to the feedback
                register used to report robot state.

        Returns:
            A single int if one register was read, otherwise a list of ints.
        """
        if self.timing is None:
            return self.communication_client.receive([start, amount_dat])

        return self._timed_call(
            self.communication_client.receive,
            ([start, amount_dat],),
            op="read",
            read_start=start,
            read_count=amount_dat,
            reg_key=self._reg_names.get(start),
        )

    def send_receive_data(
        self, read_start: int, read_count: int, write_start: int, values: list
    ):
        """Writes target registers and reads feedback in one Modbus FC 0x17 transaction.

        Args:
            read_start: Starting holding-register address to read.
            read_count: Number of registers to read.
            write_start: Starting holding-register address to write.
            values: List of uint16 register values to write (no leading address).

        Returns:
            A single int if one register was read, otherwise a list of ints.
        """
        if self.timing is None:
            return self.communication_client.send_receive(
                read_start, read_count, write_start, values
            )

        return self._timed_call(
            self.communication_client.send_receive,
            (read_start, read_count, write_start, values),
            op="readwrite",
            write_start=write_start,
            write_values=values,
            read_start=read_start,
            read_count=read_count,
            reg_key=self._reg_names.get(read_start),
        )

    def _timed_call(self, client_call, args: tuple, op: str, **info):
        """Runs one Modbus client call and records its timing.

        Args:
            client_call: Bound client method (send, receive or send_receive).
            args: Positional arguments for it.
            op: 'write', 'read' or 'readwrite'.
            **info: Register details passed to
                ``TimingRecorder.begin_transaction``.

        Returns:
            Whatever the client call returns.
        """
        timing = self.timing
        timing.begin_transaction(op, **info)
        try:
            result = client_call(*args)
        except Exception as e:
            timing.end_transaction(
                ok=False, attempts=self._client_attempts(), error=repr(e)
            )
            raise

        if op == "write":
            ok, read_values = result is True, None
        else:
            ok, read_values = result is not None, result
        timing.end_transaction(
            ok=ok, read_values=read_values, attempts=self._client_attempts()
        )
        if (
            ok
            and info.get("read_start")
            == ModbusMap().modbus_reg_map["feedback_register"]
            and isinstance(result, int)
        ):
            timing.annotate(status=result)
        return result

    def _client_attempts(self):
        """Returns how many tries the client's last call took, if it reports it."""
        attempts = getattr(self.communication_client, "last_attempts", None)
        return attempts if isinstance(attempts, int) else None

    def close_connection(self):
        """Closes the underlying transport connection."""
        self.communication_client.close()

    def _check_robot_state(self):
        """Reads and unpacks the combined robot/trajectory status byte.

        Returns:
            int: The low byte of the received 16-bit feedback value. The
            low nibble encodes the ActuatorState and the high nibble
            encodes the TrajectoryReturn state; callers (e.g.
            `wait_for_ready`) further mask this value to separate the two.

        Raises:
            ValueError: If the received value is not a 16-bit integer.
        """
        # self.logger.info(f"entering _check_robot_state")
        ret = self.receive_data()
        # self.logger.info(f"finished receive_data")

        if isinstance(ret, int) and ret <= 0xFFFF:  # Check if ret is a 16-bit value
            # high_byte = (ret >> 8) & 0xFF  # Extract upper 8 bits
            low_byte = ret & 0xFF  # Extract lower 8 bits
            # self.logger.info(f"high_byte: {high_byte}, low_byte: {low_byte}")
            return low_byte
        else:
            raise ValueError("Received data is not a 16-bit value")
        return None  # Continue waiting

    def wait_for_ready(self, timeout=15, vis=False, acceptable_state=None, pace=None):
        """Polls the hand until it reports an acceptable actuator state.

        Repeatedly calls `_check_robot_state` (one poll per `pace()` call) and logs
        the decoded ActuatorState/TrajectoryReturn on each poll, until the
        masked state matches one of the acceptable states or `timeout`
        elapses.

        Args:
            timeout: Maximum time in seconds to wait before giving up.
            vis: If True, display a tqdm progress bar while waiting.
            acceptable_state: A single ActuatorState value to wait for. If
                None, waits for any of ACTUATOR_IDLE, ACTUATOR_ERROR,
                ACTUATOR_READY, or ACTUATOR_ACTIVE.
            pace: Called before every poll. ArtusAPI passes the function that
                waits for the next send slot, so the polls keep to the
                streaming frequency. None polls without waiting.

        Returns:
            The masked actuator state (int) once it matches one of the
            acceptable states, or None if the timeout elapses first.
        """
        start_time = time.perf_counter()
        time.sleep(0.2)
        if not acceptable_state:
            acceptable_states = [
                ActuatorState.ACTUATOR_IDLE.value,
                ActuatorState.ACTUATOR_ERROR.value,
                ActuatorState.ACTUATOR_READY.value,
                ActuatorState.ACTUATOR_ACTIVE.value,
            ]
        else:
            acceptable_states = [acceptable_state]

        progressbar = (
            tqdm(total=timeout, unit="s", desc="Waiting for Robot Ready")
            if vis
            else None
        )
        while True:
            if pace is not None:
                pace()
            raw_state = self._check_robot_state()
            actuator_state = raw_state & 0x0F
            trajectory_state = (raw_state >> 4) & 0x0F
            self.logger.info(
                f"Robot state: {ActuatorState(actuator_state).name}, Trajectory: {TrajectoryReturn(trajectory_state).name}"
            )
            time_diff = time.perf_counter() - start_time
            self.ntrips += 1
            if actuator_state in acceptable_states:
                return actuator_state
            if progressbar is not None:
                if progressbar.n + time_diff >= timeout:
                    self.logger.error("Timeout waiting for robot ready")
                    break
                progressbar.update(time_diff)
            start_time = time.perf_counter()

        if actuator_state == ActuatorState.ACTUATOR_BUSY.value:
            self.logger.error("Robot Busy")
