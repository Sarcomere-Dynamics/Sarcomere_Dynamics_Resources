# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.


"""Top-level user-facing API for controlling ARTUS family robotic hands over Modbus."""

import os
import signal
import time
import warnings

from .commands import CommandHandler
from .common import protocol_codes as pc
from .common.legacy import LegacyName
from .common.modbus_map import ModbusMap, TrajectoryReturn
from .common.rate_limiter import RateLimiter
from .common.slave_id_map import expected_slave_id
from .communication.communication_handler import (
    ActuatorState,
    CommandType,
    CommunicationHandler,
)
from .data_log import (
    DEFAULT_BACKUP_COUNT,
    DEFAULT_MAX_SIZE_MB,
    DataLogger,
    quantity_units,
)
from .data_log import DEFAULT_OUTPUT_DIR as DATA_LOG_DEFAULT_DIR
from .debug import TimingRecorder, new_session_dir
from .debug.log_setup import start_session_log, stop_session_log
from .firmware_update import ActuatorUpdater
from .robot import Robot


class ArtusAPI:
    """Newer, single user-facing entry point for controlling an ARTUS hand.

    Redesigned to accommodate a more robust communication process as well as
    the newer series of hands, whereas the legacy ArtusAPI is mainly for the
    ARTUS Lite. Composes a robot handler (joint model/limits), a command
    handler (Modbus register serialization), and a communication handler
    (physical bus I/O).
    """

    # Timing recorder (artusapi.debug.TimingRecorder); None = recording off.
    timing = None
    # Data logger (artusapi.data_log.DataLogger); None = logging off.
    data_log = None
    # artus.log inside the timing session directory, while one is open.
    _session_log_path = None

    # Public in v3.0.3, internal since: the old names still work and warn.
    helper_fill_dict_from_feedback_data = LegacyName(
        "_helper_fill_dict_from_feedback_data", warn=True
    )
    helper_fill_dict_from_fingertip_forces = LegacyName(
        "_helper_fill_dict_from_fingertip_forces", warn=True
    )
    helper_decode_fault_record = LegacyName("_helper_decode_fault_record", warn=True)
    helper_fill_dict_from_motor_data = LegacyName(
        "_helper_fill_dict_from_motor_data", warn=True
    )
    string_to_registers = LegacyName("_string_to_registers", warn=True)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def __init__(
        self,
        config_file=None,
        config=None,
        logger=None,
        # optional overrides of the loaded configuration
        communication_method=None,
        communication_channel_identifier=None,
        robot_type=None,
        hand_type=None,
        communication_frequency=None,
        baudrate=None,
        timing_log=None,
        data_log=None,
    ):
        """Initializes from the robot configuration, then builds handlers and connects.

        The configuration file is loaded first (an explicit *config_file* or
        *config*, otherwise the packaged default). Robot-specific objects
        (``_robot_handler``, communication, commands) are built only after
        those settings are resolved. Keyword arguments override the file.

        Args:
            config_file: Path to the user's ``robot_config.yaml``. Ignored
                when *config* is given. When both are omitted, see
                :func:`ArtusAPI.configuration.resolve_config_file`.
            config: An already-loaded :class:`~ArtusAPI.configuration.ArtusConfig`.
            logger: Optional logger instance shared across handlers. When
                omitted, the logger created by the configuration is used.
            communication_method: Transport override, e.g. 'ModbusRTU' or
                'ModbusTCP'. Passing this does not skip port discovery
                unless *communication_channel_identifier* is also set.
            communication_channel_identifier: Serial port override (e.g.
                'COM9'). When given, automatic port/robot discovery is
                skipped.
            robot_type: Robot variant override, e.g. 'artus_talos',
                'artus_lite', 'artus_lite_plus', 'artus_scorpion',
                'artus_dex'.
            hand_type: Hand side override, e.g. 'left' or 'right'.
            communication_frequency: Maximum command send frequency in Hz.
            baudrate: Serial baudrate override (typically 115200).
            timing_log: Timing debug log override. True records to a new
                session directory under the configured output directory, a
                path records under that directory, False turns recording
                off. When omitted, the ``debug.timing`` section of the
                configuration decides (off by default). See
                :class:`artusapi.debug.TimingRecorder`.
            data_log: Data log override: the targets and feedback as a
                table, one column per joint and quantity. True logs to a new
                session directory under the configured output directory, a
                path logs under that directory, False turns it off. When
                omitted, the ``data_log`` section of the configuration
                decides (off by default). See
                :class:`artusapi.data_log.DataLogger`.
        """
        from .configuration import ArtusConfig

        self.config = (
            config
            if config is not None
            else ArtusConfig(
                config_file=config_file,
                logger=logger,
            )
        )
        self.logger = logger or self.config.logger

        settings = self._resolve_settings(
            communication_method=communication_method,
            communication_channel_identifier=communication_channel_identifier,
            robot_type=robot_type,
            hand_type=hand_type,
            communication_frequency=communication_frequency,
            baudrate=baudrate,
        )

        self.robot_type = settings["robot_type"]
        self.hand_type = settings["hand_type"]

        self.control_types = {
            "position": 3,
            "velocity": 2,
            "torque": 1,
        }

        self.control_type = self.control_types["position"]

        self._communication_handler = CommunicationHandler(
            communication_method=settings["communication_method"],
            logger=self.logger,
            port=settings["communication_channel_identifier"],
            baudrate=settings["baudrate"],
            slave_address=expected_slave_id(self.robot_type, self.hand_type),
        )
        self._robot_handler = Robot(
            robot_type=self.robot_type,
            hand_type=self.hand_type,
            logger=self.logger,
        )
        self._command_handler = CommandHandler(
            num_joints=len(self._robot_handler.robot.hand_joints),
            logger=self.logger,
        )

        self.state = ActuatorState.ACTUATOR_INITIALIZING.value

        self._communication_period = 1 / settings["communication_frequency"]
        self._rate_limiter = RateLimiter(self._communication_period)
        # True between an explicit wait_for_com_freq() and the transaction
        # that uses the slot it waited for (see _take_slot).
        self._slot_held = False

        self.timing = self._create_timing_recorder(timing_log)
        self._communication_handler.timing = self.timing
        self.data_log = self._create_data_logger(data_log)

        self.awake = False

        # set up sigint handler
        self.original_sigint_handler = signal.getsignal(signal.SIGINT)
        signal.signal(signal.SIGINT, self._sigint_handler)

        self.connect()

    @staticmethod
    def copy_default_config(dest):
        """Writes the packaged robot_config.yaml template to *dest*.

        Args:
            dest: File path, or a directory (writes ``robot_config.yaml``
                inside it).

        Returns:
            The Path of the written file.
        """
        from .configuration import copy_default_config as _copy_default_config

        return _copy_default_config(dest)

    def connect(self):
        """Opens the underlying communication channel to the hand."""
        self._communication_handler.open_connection()

    def disconnect(self):
        """Closes the communication channel and restores the original SIGINT handler."""
        self._communication_handler.close_connection()
        signal.signal(signal.SIGINT, self.original_sigint_handler)
        if self.timing is not None:
            self.logger.info(self.timing.format_summary())
            self.timing.close()
            stop_session_log(self.logger, self._session_log_path)
            self._session_log_path = None
        if self.data_log is not None:
            self.data_log.close()

    def wake_up(self, control_type: int = 3, wait: bool = True):
        """Wakes up the hand and sets its control type.

        Sends the start command (which runs LL and stroke calibration if the
        hand needs it). By default it waits for the hand to report a ready
        state and retries once if the hand reports it is asleep.

        Args:
            control_type: Control type to wake up with -- 3 for position
                control, 2 for velocity control, 1 for torque control
                (maximum 3 bits).
            wait: If True (default), poll the robot status until the hand is
                ready. If False, return right after sending the command so
                the caller can check the status and motor diagnostics itself.
        """
        wake_command = self._command_handler.get_robot_start_command(
            control_type=control_type
        )

        self.control_type = control_type
        self._take_slot()
        self._communication_handler.send_data(wake_command)
        self._rate_limiter.reset()

        if not wait:
            # Readiness is not confirmed; the caller checks the status itself.
            self.awake = True
            return

        ready_result = self._communication_handler.wait_for_ready(
            vis=False, timeout=30, pace=self._take_slot
        )
        if not ready_result:
            self.logger.error("Hand timed out waiting for ready")
        elif ready_result == ActuatorState.ACTUATOR_SLEEP.value:
            self.wake_up(control_type=control_type)
        else:
            self.logger.info("Hand ready")
            self.state = ActuatorState.ACTUATOR_IDLE
            self.awake = True

    def sleep(self):
        """Sends the sleep command, putting the hand into a low-power/idle state."""
        sleep_command = self._command_handler.get_sleep_command()
        self._take_slot()
        self._communication_handler.send_data(sleep_command)
        self._rate_limiter.reset()

    def estop(self):
        """Sends the emergency stop command.

        Accepted from any state except ACTUATOR_SLEEP (motors are already off
        there, so the firmware rejects it with REJECTED_STATE). Every motor is
        stopped and reports ESTOP_REQUESTED, and the hand enters
        ACTUATOR_ERROR with fault reason ESTOP. Call ``clear_errors()`` to
        return to ACTUATOR_IDLE, then ``wake_up()`` before moving again.
        """
        estop_command = self._command_handler.get_estop_command()
        self._take_slot()
        self._communication_handler.send_data(estop_command)
        self._rate_limiter.reset()
        self.awake = False

    def set_control_type(self, control_type: int):
        """Sets the active control type of the hand.

        Args:
            control_type: Control type value from ``self.control_types``
                (1 for torque control, 2 for velocity control, 3 for position
                control).

        Returns:
            True if the control type was valid and set, False otherwise.
        """
        if control_type not in self.control_types.values():
            self.logger.error(f"Control type {control_type} is not valid")
            return False
        self.control_type = control_type
        return True

    def clear_errors(self):
        """Explicitly clear latched actuator errors.

        The firmware consumes this command only when the hand is in
        ACTUATOR_ERROR (primary recovery path) or ACTUATOR_IDLE (no-op
        refresh). It is silently ignored in every other state so mid-operation
        error bookkeeping is not wiped.

        There is no dedicated ack register - confirm the clear by polling
        ``get_error_report()`` and the robot status register (expect
        ``ACTUATOR_IDLE`` and all joint error_report values zeroed).
        """
        clear_errors_command = self._command_handler.get_clear_errors_command()
        self._take_slot()
        self._communication_handler.send_data(clear_errors_command)
        self._rate_limiter.reset()

    def calibrate(self, joint=0, wait=True):
        """Runs the calibration routine on the hand.

        Sends the calibration command (LL then stroke), optionally scoped to
        a single joint. By default it blocks until the hand reports it is
        ready again.

        Args:
            joint: Joint index to calibrate. If 0 (default), calibrates all
                joints/strokes.
            wait: If True (default), poll the robot status until the hand is
                ready. If False, return right after sending the command so
                the caller can check the status and motor diagnostics itself.
        """
        if not self._check_awake():
            return
        calibrate_cmd = self._command_handler.get_calibration_command()
        if joint > 0:
            self.logger.info(f"Calibrating joint {joint}")
            calibrate_cmd.append(joint)

        self._take_slot()
        self._communication_handler.send_data(calibrate_cmd)
        if not wait:
            self.state = ActuatorState.ACTUATOR_CALIBRATING_LL.value
            return
        time.sleep(3)
        self._rate_limiter.reset()
        self.state = ActuatorState.ACTUATOR_CALIBRATING_STROKE.value

        # wait for hand state ready
        if not self._communication_handler.wait_for_ready(
            vis=True, timeout=10, pace=self._take_slot
        ):
            self.logger.error("Hand timed out waiting for ready")
        else:
            self.logger.info("Hand ready")
            self.state = ActuatorState.ACTUATOR_IDLE.value

    def reset(self, joints=None):
        """Sends a reset command for the given number of joints.

        Args:
            joints: Joint # to reset. If None, prompts on stdin for
                a value between 0 and the robot's total joint count.
        """
        if (
            joints is None
            or joints < 0
            or joints > self._robot_handler.robot.number_of_joints - 1
        ):
            self.logger.error(f"Invalid joint number: {joints}")
            return
        reset_command = self._command_handler.get_reset_command(joints)
        self._take_slot()
        self._communication_handler.send_data(reset_command)

        # wait for hand state ready
        if not self._communication_handler.wait_for_ready(
            vis=False, pace=self._take_slot
        ):
            self.logger.error("Hand timed out waiting for ready")
        else:
            self.logger.info("Hand ready")

    def soft_reset(self, joints=None):
        """Sends a reset command for the given number of joints.

        Args:
            joints: Number of joints to reset. If None, prompts on stdin for
                a value between 0 and the robot's total joint count.
        """
        if (
            joints is None
            or joints < 0
            or joints > self._robot_handler.robot.number_of_joints - 1
        ):
            self.logger.error(f"Invalid joint number: {joints}")
            return
        soft_reset_command = self._command_handler.get_soft_reset_command(joints)
        self._take_slot()
        self._communication_handler.send_data(soft_reset_command)

        # wait for hand state ready
        if not self._communication_handler.wait_for_ready(
            vis=False, pace=self._take_slot
        ):
            self.logger.error("Hand timed out waiting for ready")
        else:
            self.logger.info("Hand ready")

    def get_robot_calibrate(self, hand_type: str | None = None) -> bool:
        """Reads the calibrate flag from the loaded configuration.

        Args:
            hand_type: ``'left'`` or ``'right'``. Defaults to this
                instance's ``hand_type``.

        Returns:
            True if the calibrate flag is set for that hand.
        """
        return self.config.get_robot_calibrate(hand_type or self.hand_type)

    def get_robot_wake_up(self, hand_type: str | None = None) -> bool:
        """Reads the start_robot (wake up) flag from the loaded configuration.

        Args:
            hand_type: ``'left'`` or ``'right'``. Defaults to this
                instance's ``hand_type``.

        Returns:
            True if the start_robot flag is set for that hand.

        Raises:
            ValueError: If hand_type is given but is not 'left' or 'right'.
        """
        return self.config.get_robot_wake_up(hand_type or self.hand_type)

    def wait_for_com_freq(self):
        """Blocks until the next send slot of the configured frequency.

        Every call that puts a transaction on the bus waits for its slot
        itself, so this is only needed to line something else up with the
        schedule. The slot waited for here is used by the next transaction,
        which then does not wait a second time.

        Use it to keep targets fresh in a streaming loop: a target call
        packs its values before it waits for the slot, so they can be up to
        one communication period old when sent. Call this first, compute the
        targets when it returns, then send them; they go out at once.

        Returns:
            True once it is safe to send the next command.
        """
        self._wait_slot()
        self._slot_held = True
        return True

    def set_joint_targets(self, joints: dict, injected_control_type: int | None = None):
        """Sends joint commands to the hand.

        Args:
            joints: Dictionary of joints to set. Can have any
                combination of target_angle, target_velocity, or
                target_effort (legacy alias: target_force) -- converted to
                the correct command based on the control type.
            injected_control_type: If provided, overrides the derived
                available-control bitmask with this control type instead of
                using what ``joints`` implies.

        Warning:
            The targets can be up to one communication period old when they
            reach the hand (20 ms at 50 Hz). The command is packed from
            ``joints`` first and then waits for its send slot, so in a
            steady loop the values on the bus were computed almost a full
            period earlier. To send fresh targets, call
            ``wait_for_com_freq()`` first, compute the targets after it
            returns, then call this: the write uses the slot already waited
            for and goes out at once. With more than one field, only the
            first write uses that slot; each further field waits one more
            period.

        Returns:
            True if the command was sent successfully, False if the joint
            dictionary contained no valid data. None if the hand is not
            awake.
        """
        if not self._check_awake():
            return

        self._timing_begin_cycle()
        available_control = self._robot_handler.set_joint_targets(joints, name=True)
        self.logger.debug("Available control: %s", available_control)

        if available_control == 0:
            self.logger.warning("No valid data in joint dictionary to send")
            return False

        if injected_control_type is not None:
            available_control = 1 << injected_control_type

        if (available_control & 0b100) != 0 and self.control_type == self.control_types[
            "position"
        ]:
            set_joint_targets_cmd = self._command_handler.get_target_position_command(
                self._robot_handler.robot.hand_joints
            )
            # Stale targets: the command above is already packed, and this
            # wait can last up to one communication period. Nothing is
            # queued; the packed values are simply that old when they go
            # out. A caller avoids it with wait_for_com_freq() before
            # computing the targets (see the docstring).
            self._take_slot()
            sent = self._communication_handler.send_data(
                set_joint_targets_cmd, CommandType.TARGET_COMMAND.value
            )
            self._note_transaction(target_field="position", delivered=sent)
        if (available_control & 0b10) != 0 and self.control_type >= self.control_types[
            "velocity"
        ]:
            set_joint_targets_cmd = self._command_handler.get_target_velocity_command(
                self._robot_handler.robot.hand_joints
            )
            self._take_slot()
            sent = self._communication_handler.send_data(
                set_joint_targets_cmd, CommandType.TARGET_COMMAND.value
            )
            self._note_transaction(target_field="velocity", delivered=sent)
        if (available_control & 0b1) != 0 and self.control_type >= self.control_types[
            "torque"
        ]:
            set_joint_targets_cmd = self._command_handler.get_target_effort_command(
                self._robot_handler.robot.hand_joints
            )
            self._take_slot()
            sent = self._communication_handler.send_data(
                set_joint_targets_cmd, CommandType.TARGET_COMMAND.value
            )
            self._note_transaction(target_field="effort", delivered=sent)
        return True

    def set_home_position(self):
        """Moves the hand to its home position at the default velocity."""
        if not self._check_awake():
            return
        # create hand joint dict with zero value angles
        self._robot_handler.set_home_position()
        robot_set_home_position_cmd = self._command_handler.get_target_position_command(
            self._robot_handler.robot.hand_joints
        )
        self._timing_begin_cycle()
        self._take_slot()
        sent = self._communication_handler.send_data(
            robot_set_home_position_cmd, CommandType.TARGET_COMMAND.value
        )
        self._note_transaction(target_field="position", delivered=sent)

    def set_get_joint_angles(self, joints: dict):
        """Writes target positions and reads feedback positions in one FC 0x17.

        Args:
            joints: Dictionary of joint targets (must include angles).

        Returns:
            Dict mapping joint name to feedback position, False if no valid
            data, or None if the hand is not awake.
        """
        return self._set_get_joint_field(
            joints,
            self._command_handler.get_target_position_command,
            "feedback_position_start_reg",
        )

    def set_get_joint_speeds(self, joints: dict):
        """Writes target velocities and reads feedback velocities in one FC 0x17.

        Args:
            joints: Dictionary of joint targets (must include velocities).

        Returns:
            Dict mapping joint name to feedback velocity, False if no valid
            data, or None if the hand is not awake.
        """
        return self._set_get_joint_field(
            joints,
            self._command_handler.get_target_velocity_command,
            "feedback_velocity_start_reg",
        )

    def set_get_joint_effort(self, joints: dict):
        """Writes target effort and reads feedback effort in one FC 0x17.

        On Dex and Talos this is joint torque in Nm. On Scorpion it is
        force at the jaws in N. On Lite it is joint force in N.

        Args:
            joints: Dictionary of joint targets (must include
                ``target_effort`` or the legacy ``target_force``).

        Returns:
            Dict mapping joint name to feedback effort, False if no valid
            data, or None if the hand is not awake.
        """
        return self._set_get_joint_field(
            joints,
            self._command_handler.get_target_effort_command,
            "feedback_effort_start_reg",
        )

    def get_joint_angles(self, start_reg: int | None = None):
        """Reads joint angular position feedback from the hand.

        Args:
            start_reg: Unused. Kept so old call sites that passed a register
                still run. ``get_joint_angles()`` always reads positions; pass
                nothing. For other fields, call that field's named getter.

        Returns:
            Dict mapping joint name to feedback position value, or None if
            the hand is not awake.
        """
        if start_reg is not None:
            preferred = None
            try:
                preferred = ModbusMap().FEEDBACK_GETTERS.get(
                    self._resolve_feedback_key(start_reg)
                )
            except ValueError:
                pass
            if preferred and preferred != "get_joint_angles":
                warnings.warn(
                    f"get_joint_angles() always reads joint positions. "
                    f"Use {preferred}() instead.",
                    UserWarning,
                    stacklevel=2,
                )
            else:
                warnings.warn(
                    "get_joint_angles() does not take a register; "
                    "it always reads joint positions.",
                    UserWarning,
                    stacklevel=2,
                )
        return self._get_feedback_data("feedback_position_start_reg")

    def get_joint_speeds(self):
        """Reads joint velocity feedback from the hand.

        Returns:
            Dict mapping joint name to feedback velocity value, or None if
            the hand is not awake.
        """
        return self._get_feedback_data("feedback_velocity_start_reg")

    def get_joint_effort(self):
        """Reads joint effort feedback from the hand.

        On Dex and Talos this is joint torque in Nm. On Scorpion it is
        force at the jaws in N. On Lite it is joint force in N.

        Returns:
            Dict mapping joint name to feedback effort, or None if the
            hand is not awake.
        """
        return self._get_feedback_data("feedback_effort_start_reg")

    def get_joint_temperatures(self):
        """Reads per-joint temperature feedback from the hand.

        Returns:
            Dict mapping joint name to feedback temperature value, or None
            if the hand is not awake.
        """
        return self._get_feedback_data("feedback_temperature_start_reg")

    def get_fingertip_forces(self):
        """Reads the fingertip forces from the hand.

        This matches the decoded x/y/z samples from the bus;
        ``robot.force_sensors`` is updated in parallel for object access.

        Returns:
            Dict keyed by finger name (e.g. thumb, index, ...), each value is
            ``{'x': float, 'y': float, 'z': float}``. None if the hand is not
            awake.
        """
        return self._get_feedback_data("feedback_force_sensor_start_reg")

    def get_voltage(self):
        """Reads the hand's supply voltage feedback.

        Returns:
            Decoded voltage as a float, or None if the hand is not awake.
        """
        return self._get_feedback_data("feedback_voltage_start_reg")

    def get_avg_temperature(self):
        """Reads the hand's average temperature feedback.

        Returns:
            Decoded average temperature as a float, or None if the hand is
            not awake.
        """
        return self._get_feedback_data("feedback_avg_temperature_start_reg")

    def get_hand_feedback_data(self) -> bool:
        """Reads all feedback types supported by the connected robot.

        Iterates ``self._robot_handler.robot.available_feedback_types`` and
        fetches each one through ``_get_feedback_data``, which handles the
        per-field read size and return shape.

        Returns:
            True once all available feedback types have been read, or None
            if the hand is not awake.
        """
        if not self._check_awake():
            return

        for feedback_type in self._robot_handler.robot.available_feedback_types:
            self._get_feedback_data(feedback_type)
        return True

    def get_robot_status(self):
        """Reads and decodes the hand's current actuator and trajectory state.

        Returns:
            Tuple of (actuator_state_name, trajectory_return_name) as
            strings, or None if the raw status value could not be decoded.
        """
        robot_state = None
        self._take_slot()
        try:
            robot_state = self._communication_handler._check_robot_state()
            actuator_state = ActuatorState(robot_state & 0b00001111).name
            trajectory_return = TrajectoryReturn((robot_state & 0b11110000) >> 4).name
            self.logger.info(
                f"Actuator state: {actuator_state}, Trajectory return: {trajectory_return}"
            )
            return actuator_state, trajectory_return
        except ValueError:
            self.logger.error(f"Invalid actuator state: {robot_state}")
            return None

    def get_error_report(self):
        """Reads the per-joint actuator error bitfield report from the hand.

        Returns:
            Dict mapping joint name to its decoded error report value, or
            None if the hand is not awake.
        """
        return self._get_feedback_data("feedback_actuator_error_reg")

    # ------------------------------------------------------------------
    # Master status + per-motor diagnostics (registers 700-812, firmware
    # 2026-11 and later). Codes and meanings: common/protocol_codes.py.
    # ------------------------------------------------------------------

    def get_fault_report(self):
        """Reads why the hand is in ERROR, and what happened to the last command.

        Read this whenever the status is ACTUATOR_ERROR: it names the cause
        even when every joint error word is 0 (ESTOP, lost communication, a
        bad command argument, a calibration step without a motor fault).

        Returns:
            The dict from ``_helper_decode_fault_record`` (``reason`` is
            ``NONE`` when no fault is latched), or None if the hand is not
            awake.
        """
        return self._get_feedback_data(ModbusMap().FAULT_FEEDBACK_KEY)

    def get_last_command_result(self):
        """Reads whether the master accepted the last command sent to it.

        Returns:
            ``{"command": name, "result": name, "description": text}`` --
            result ACCEPTED, REJECTED_STATE (not valid now / not handled) or
            REJECTED_ERROR (hand in ERROR). None if the hand is not awake.
        """
        fault = self.get_fault_report()
        if fault is None:
            return None
        return {
            "command": fault["last_command"],
            "result": fault["last_command_result"],
            "description": fault["last_command_description"],
        }

    def get_motor_error_report(self):
        """Reads each motor board's own error_report (registers 710+).

        Unlike the per-joint words, these are not merged across the motors of
        a joint and never carry the master's calibration bits. Decode one with
        ``protocol_codes.decode_slave_error``.

        Returns:
            Dict motor name -> uint32, or None (not awake / not supported).
        """
        return self._get_feedback_data("feedback_motor_error_reg")

    def get_motor_status(self):
        """Reads each motor board's axis state and last procedure result.

        Returns:
            Dict motor name -> ``{"axis_state", "procedure_result"}`` names,
            or None (not awake / not supported).
        """
        return self._get_feedback_data("feedback_motor_status_reg")

    def get_motor_flags(self):
        """Reads the master's per-motor flags (LL_FAILED, STROKE_FAILED,
        COMM_LOST, NO_RESPONSE).

        Returns:
            Dict motor name -> list of flag names, or None (not awake / not
            supported).
        """
        return self._get_feedback_data("feedback_motor_flags_reg")

    def get_motor_diagnostics(self, only_problems: bool = True):
        """Reads every per-motor register and merges them per motor.

        Args:
            only_problems: Leave out motors with no error, no flags and a
                SUCCESS / BUSY procedure result.

        Returns:
            Dict motor name -> ``{"error_report": "0x........", "errors":
            [...], "drv_fault_status": int | None, "axis_state": name,
            "procedure_result": name, "flags": [...]}``, or None (not awake /
            not supported).
        """
        errors = self.get_motor_error_report()
        status = self.get_motor_status()
        flags = self.get_motor_flags()
        if errors is None or status is None or flags is None:
            return None
        out = {}
        for name, word in errors.items():
            slave = pc.decode_slave_error(word)
            entry = {
                "error_report": f"0x{word:08X}",
                "errors": slave["flags"],
                "drv_fault_status": slave["drv_fault_status"],
                "axis_state": status.get(name, {}).get("axis_state"),
                "procedure_result": status.get(name, {}).get("procedure_result"),
                "flags": flags.get(name, []),
            }
            healthy = (
                word == 0
                and not entry["flags"]
                and entry["procedure_result"] in ("SUCCESS", "BUSY")
            )
            if only_problems and healthy:
                continue
            out[name] = entry
        return out

    def update_actuator(self, file_location=None, drivers_to_flash=0):
        """Flashes new firmware to one or all actuator drivers on the hand.

        Prompts on stdin for any missing arguments (binary file path and/or
        which drivers to flash), sends the firmware command, then streams the
        firmware file to the hand and polls status until flashing completes.

        Args:
            file_location: Absolute path to the ``.bin`` firmware file. If
                None or not ending in ``.bin``, prompted for on stdin.
            drivers_to_flash: Which driver(s) to flash -- 0-5 for a specific
                actuator mapped to a joint number, or 6 for all actuators. If
                None, prompted for on stdin.
        """

        if file_location is None or not file_location.endswith(".bin"):
            self.logger.error(f"Invalid file location: {file_location}")
            return

        self._firmware_updater = ActuatorUpdater(
            communication_handler=self._communication_handler,
            command_handler=self._command_handler,
            file_location=file_location,
            logger=self.logger,
        )

        fw_size = self._firmware_updater.get_bin_file_info()

        # get driver to flash
        if (
            drivers_to_flash == None
            or drivers_to_flash < 0
            or drivers_to_flash > self._robot_handler.robot.number_of_controllers
        ):
            self.logger.error(f"Invalid driver number: {drivers_to_flash}")
            return

        # send commmand
        firmware_cmd = self._command_handler.get_firmware_command(drivers_to_flash)
        # sent firmware upload command to command register
        self._take_slot()
        self._communication_handler.send_data(firmware_cmd)
        self._rate_limiter.reset()

        time.sleep(0.5)

        # send firmware data
        self._firmware_updater.upload_firmware(fw_size)

        # wait for hand state ready
        while self.get_robot_status()[0] == ActuatorState.ACTUATOR_FLASHING.name:
            self.logger.info("Waiting for firmware update to complete")
            time.sleep(2)

    def get_wifi_config(self, wifi_name: str, wifi_pass: str):
        """Writes new WiFi credentials to the hand and reads back its IP.

        Writes new WiFi credentials to the hand's onboard config over Modbus and
        reads back the IP address it was assigned. Applicable to hands with a
        WiFi-capable communication module; on wired transports (ModbusRTU,
        ModbusTCP) this still exercises the onboard config write/ack flow but
        the reported IP reflects the WiFi radio regardless of the transport
        used to send this command.

        Sequence per parameter (SSID, then password):
          1. send update_config_command -> hand enters ACTUATOR_CONFIG
          2. send the length-prefixed register payload for the value
          3. wait for ACTUATOR_CONFIG_FINISH ack
        Then read the assigned IP from the feedback position registers.

        Args:
            wifi_name: WiFi SSID to write to the hand.
            wifi_pass: WiFi password to write to the hand.
        """
        ssid_regs = self._string_to_registers(wifi_name)
        pass_regs = self._string_to_registers(wifi_pass)

        config_types = [1, 2]  # 1 -> wifi name, 2 -> wifi pass
        labels = {1: "wifi name", 2: "wifi pass"}
        regs = {1: ssid_regs, 2: pass_regs}
        values = {1: wifi_name, 2: wifi_pass}

        for config_type in config_types:
            config_command = self._command_handler.update_config_command(config_type)
            self._take_slot()
            self._communication_handler.send_data(config_command)

            ready_result = self._communication_handler.wait_for_ready(
                vis=False,
                pace=self._take_slot,
                acceptable_state=ActuatorState.ACTUATOR_CONFIG.value,
                timeout=30,
            )
            if not ready_result:
                self.logger.error("Hand timed out waiting for ready")
                continue

            length_command = self._command_handler.update_config_len_command(
                regs[config_type], values[config_type]
            )
            self._take_slot()
            self._communication_handler.send_data(
                length_command, CommandType.CONFIG_COMMAND.value
            )

            ready_result = self._communication_handler.wait_for_ready(
                vis=False,
                pace=self._take_slot,
                acceptable_state=ActuatorState.ACTUATOR_CONFIG_FINISH.value,
                timeout=10,
            )
            if not ready_result:
                self.logger.error("Hand timed out waiting for ready")
            else:
                self.logger.info(f"Finished writing {labels[config_type]}")
            time.sleep(0.2)

        self._take_slot()
        feedback_data = self._communication_handler.receive_data(
            amount_dat=4,
            start=ModbusMap().modbus_reg_map["feedback_position_start_reg"],
        )

        bytes_out = []
        for reg in feedback_data[:2]:  # only first 2 registers contain the IP
            bytes_out.append((reg >> 8) & 0xFF)
            bytes_out.append(reg & 0xFF)

        ip_address = ".".join(str(b) for b in bytes_out)

        if ip_address == "0.0.0.0":
            self.logger.info("WiFi failed to connect. Please retry.")
        else:
            self.logger.info(
                f"WiFi parameters set as:\nWiFi name: {wifi_name}\nWiFi pass: {wifi_pass}\nIP address: {ip_address}\nRestart the API with the corresponding IP address."
            )

    def get_feedback_data(self, start_reg: int | None = None):
        """Reads feedback by ModbusMap key or register address.

        Prefer the named getters (``get_joint_angles``, ``get_joint_effort``,
        ``get_voltage``, ...). This method is the low-level path they wrap.
        Calling it with a field that has a named getter warns and still
        reads that field.

        Args:
            start_reg: Either a ModbusMap key name (e.g.
                ``'feedback_effort_start_reg'``) or its starting Modbus
                register address, as defined in
                ``ModbusMap().modbus_reg_map``. The legacy key
                ``'feedback_force_start_reg'`` is still accepted.

        Returns:
            For whole-hand scalar fields (``slave_id_reg``,
            ``feedback_voltage_start_reg``,
            ``feedback_avg_temperature_start_reg``), the single decoded
            value. For ``feedback_force_sensor_start_reg``, a dict keyed by
            finger name. Otherwise, a dict mapping joint name to its decoded
            feedback value. None if the hand is not awake.

        Raises:
            ValueError: If ``start_reg`` does not match a known key or
                address in ``ModbusMap().modbus_reg_map``.
        """
        if not start_reg:
            self.logger.error(
                "No register provided. Use get_joint_angles(), "
                "get_joint_speeds(), get_joint_effort(), "
                "get_joint_temperatures(), get_fingertip_forces(), "
                "get_voltage(), get_avg_temperature(), get_error_report(), "
                "get_fault_report(), or get_motor_diagnostics()."
            )
            return
        key = self._resolve_feedback_key(start_reg)
        preferred = ModbusMap().FEEDBACK_GETTERS.get(key)
        if preferred:
            warnings.warn(
                f"Use {preferred}() instead of get_feedback_data({start_reg!r}).",
                UserWarning,
                stacklevel=2,
            )
        return self._get_feedback_data(start_reg)

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    @staticmethod
    def _string_to_registers(s: str) -> list:
        """Converts a string into a list of 16-bit Modbus register values.

        Each register holds two ASCII bytes; the byte string is null-padded
        to an even length before packing.

        Args:
            s: String to convert (encoded as UTF-8).

        Returns:
            List of 16-bit integers, each packing two bytes of the string.
        """
        data = s.encode("utf-8")

        # pad to even length
        if len(data) % 2 != 0:
            data += b"\x00"

        registers = []
        for i in range(0, len(data), 2):
            reg = (data[i] << 8) | data[i + 1]
            registers.append(reg)

        return registers

    def _resolve_settings(
        self,
        communication_method,
        communication_channel_identifier,
        robot_type,
        hand_type,
        communication_frequency,
        baudrate,
    ):
        """Resolves constructor overrides against the loaded configuration.

        Reads the connected-hand block from ``self.config`` first. When no
        explicit port is given, runs automatic port/robot discovery so
        ``robot_type`` / ``hand_type`` / the channel identifier are known
        before handlers are constructed.

        Args:
            communication_method: Optional transport override.
            communication_channel_identifier: Optional port override. When
                set, pre-flight discovery is skipped.
            robot_type: Optional robot variant override.
            hand_type: Optional hand-side override.
            communication_frequency: Optional send-frequency override.
            baudrate: Optional serial baudrate override.

        Returns:
            Dict of resolved ``robot_type``, ``hand_type``,
            ``communication_method``, ``communication_channel_identifier``,
            ``baudrate``, and ``communication_frequency``.

        Raises:
            ValueError: If no connected robot is in the config and
                ``robot_type`` / ``hand_type`` were not provided.
        """
        try:
            robot_cfg = self.config.get_connected_robot()
        except ValueError:
            robot_cfg = None

        skip_preflight = (
            communication_channel_identifier is not None
            or communication_method == "ModbusTCP"
            or (
                robot_cfg is not None
                and getattr(robot_cfg, "communication_method", "ModbusRTU")
                == "ModbusTCP"
            )
        )
        if robot_cfg is not None and not skip_preflight:
            robot_cfg = self.config._preflight(robot_cfg, self.logger)

        def pick(override, attr, default):
            if override is not None:
                return override
            if robot_cfg is not None and hasattr(robot_cfg, attr):
                return getattr(robot_cfg, attr)
            return default

        resolved_robot_type = pick(robot_type, "robot_type", None)
        resolved_hand_type = pick(hand_type, "hand_type", None)
        if resolved_robot_type is None or resolved_hand_type is None:
            raise ValueError(
                "No connected robot in the configuration file and "
                "robot_type/hand_type were not provided."
            )

        return {
            "robot_type": resolved_robot_type,
            "hand_type": resolved_hand_type,
            "communication_method": pick(
                communication_method, "communication_method", "ModbusRTU"
            ),
            "communication_channel_identifier": pick(
                communication_channel_identifier,
                "communication_channel_identifier",
                "COM9",
            ),
            "baudrate": pick(baudrate, "baudrate", 115200),
            "communication_frequency": (
                communication_frequency
                if communication_frequency is not None
                else getattr(robot_cfg, "streaming_frequency", 50)
                if robot_cfg is not None
                else 50
            ),
        }

    def _create_timing_recorder(self, timing_log):
        """Builds the timing recorder, or returns None when recording is off.

        Args:
            timing_log: The constructor's ``timing_log`` argument.

        Returns:
            A started :class:`~artusapi.debug.TimingRecorder`, or None.
        """
        debug_cfg = getattr(self.config.config, "debug", None)
        timing_cfg = getattr(debug_cfg, "timing", None)
        enabled, output_dir = self._log_switch(timing_cfg, timing_log)
        if not enabled:
            return None

        session_dir = new_session_dir(output_dir)
        recorder = TimingRecorder(
            output_dir=session_dir,
            record_payloads=bool(getattr(timing_cfg, "record_payloads", True)),
            meta=self._session_meta(),
            logger=self.logger,
        )
        self._session_log_path = start_session_log(self.logger, session_dir)
        self.logger.info(f"Timing log: {session_dir}")
        return recorder

    def _create_data_logger(self, data_log):
        """Builds the data logger, or returns None when logging is off.

        Args:
            data_log: The constructor's ``data_log`` argument.

        Returns:
            A started :class:`~artusapi.data_log.DataLogger`, or None.
        """
        section = getattr(self.config.config, "data_log", None)
        enabled, output_dir = self._log_switch(section, data_log)
        if not enabled:
            return None

        session_dir = new_session_dir(
            output_dir if output_dir is not None else DATA_LOG_DEFAULT_DIR
        )
        data_logger = DataLogger(
            self._robot_handler.robot,
            output_dir=session_dir,
            meta=self._session_meta(),
            logger=self.logger,
            # max_size_mb: null in the YAML means no cap
            max_size_mb=getattr(section, "max_size_mb", DEFAULT_MAX_SIZE_MB),
            backup_count=getattr(section, "backup_count", DEFAULT_BACKUP_COUNT),
        )
        self.logger.info(f"Data log: {session_dir}")
        return data_logger

    @staticmethod
    def _log_switch(section, override) -> tuple[bool, str | os.PathLike | None]:
        """Decides whether a session log is on, and where it goes.

        Args:
            section: The log's configuration section (``enabled``,
                ``output_dir``), or None if the file has none.
            override: The constructor argument: None defers to the section,
                True/False turns the log on/off, a path turns it on there.

        Returns:
            Tuple of (enabled, output_dir). output_dir is None when neither
            the section nor the override names one.
        """
        enabled = bool(getattr(section, "enabled", False))
        output_dir = getattr(section, "output_dir", None)
        if override is not None:
            enabled = bool(override)
            if isinstance(override, (str, os.PathLike)):
                output_dir = override
        return enabled, output_dir

    def _session_meta(self) -> dict:
        """Description of the connected hand stored with every session log."""
        robot = self._robot_handler.robot
        return {
            "robot_type": self.robot_type,
            "hand_type": self.hand_type,
            "joint_names": list(robot.joint_names),
            "motor_names": list(getattr(robot, "motor_names", None) or []),
            "communication_method": self._communication_handler.communication_method,
            "communication_frequency_hz": 1 / self._communication_period,
            "units": quantity_units(robot),
        }

    def _sigint_handler(self, signum, frame):
        """Handles SIGINT by putting the hand to sleep before disconnecting.

        Args:
            signum: Signal number delivered by the OS.
            frame: Current stack frame at the time the signal was received.
        """
        self.logger.info("Ctrl+C detected. Calling sleep and disconnecting.")
        self.sleep()
        self.disconnect()
        self.original_sigint_handler(signum, frame)

    def _check_awake(self):
        """Checks whether the hand is awake and ready to accept commands.

        Returns:
            True (currently a stub check; the underlying awake gating is
            commented out).
        """
        # if not self.awake:
        #     self.logger.warning(f'Hand not ready, send `wake_up` command')
        #     return False
        return True

    def _wait_slot(self):
        """Blocks until the next send slot and notes the wait in the timing log."""
        timing = self.timing
        if timing is None:
            self._rate_limiter.wait()
            return
        t_wait = time.perf_counter_ns()
        timing.note_wait(t_wait, self._rate_limiter.wait())

    def _take_slot(self):
        """Takes one send slot for the transaction about to go on the bus.

        Called right before every transaction, so no two of them are closer
        than one communication period. Uses the slot a preceding
        ``wait_for_com_freq()`` already waited for, if there is one.
        """
        if self._slot_held:
            self._slot_held = False
            return
        self._wait_slot()

    def _timing_begin_cycle(self):
        """Starts a new timing cycle for the API call being entered."""
        if self.timing is not None:
            self.timing.begin_cycle()

    def _note_transaction(
        self,
        target_field: str | None = None,
        feedback_key: str | None = None,
        feedback: list | None = None,
        delivered=True,
    ) -> None:
        """Passes one finished transaction to the timing and data logs.

        Called right after every transaction that writes targets or reads
        feedback. Does nothing when both logs are off.

        Args:
            target_field: ``position``, ``velocity`` or ``effort`` when the
                transaction wrote targets; their values are read off the
                joints.
            feedback_key: ModbusMap key of the feedback block read.
            feedback: Decoded values read, in bus order.
            delivered: The client's result for a write. A falsy result
                leaves the targets out of the data log: the hand did not
                acknowledge them.
        """
        timing, data_log = self.timing, self.data_log
        if timing is None and data_log is None:
            return
        targets = (
            self._target_values(
                self._command_handler.target_attr_by_field[target_field]
            )
            if target_field is not None
            else None
        )
        if timing is not None:
            fields = {
                "reg_key": feedback_key,
                "target_field": target_field,
                "targets": targets,
                "feedback": feedback,
            }
            timing.annotate(**{k: v for k, v in fields.items() if v is not None})
        if data_log is not None:
            data_log.record(
                target_field=target_field,
                targets=targets if delivered else None,
                feedback_key=feedback_key,
                feedback=feedback,
            )

    def _target_values(self, attr: str) -> list:
        """Returns one target attribute of every joint, in joint order."""
        return [
            getattr(joint, attr, None)
            for joint in self._robot_handler.robot.hand_joints.values()
        ]

    def _check_communication_frequency(self, last_time: float | None = None):
        """Takes the next send slot if the communication period has elapsed.

        The slots sit on a fixed-period schedule (see
        :class:`~artusapi.common.rate_limiter.RateLimiter`), so a True result
        also moves the schedule on by one period.

        Args:
            last_time: Unused; kept for callers of the previous signature.

        Returns:
            True if a command may be sent now, False if one was sent too
            recently.
        """
        return self._rate_limiter.try_acquire()

    def _feedback_register_count(self, feedback_reg_key: str) -> int:
        """Computes how many holding registers to read for a feedback field.

        Delegates layout (scalar vs per-joint vs fingertip) to
        ``ModbusMap.feedback_register_count``; this wrapper supplies the
        connected robot's joint and force-sensor counts.

        Args:
            feedback_reg_key: Key in ``ModbusMap.data_type_multiplier_map`` /
                ``modbus_reg_map`` (e.g. ``feedback_position_start_reg``).

        Returns:
            Number of consecutive 16-bit registers to request.
        """
        sensors = self._robot_handler.robot.force_sensors or {}
        motors = getattr(self._robot_handler.robot, "motor_names", None) or []
        return ModbusMap().feedback_register_count(
            feedback_reg_key,
            self._robot_handler.robot.number_of_joints,
            len(sensors),
            len(motors),
        )

    def _resolve_feedback_key(self, start_reg) -> str:
        """Resolves a feedback field name or register address to a ModbusMap key.

        Args:
            start_reg: Either a ModbusMap key name (e.g.
                ``'feedback_effort_start_reg'``) or its Modbus register address.

        Returns:
            The matching key in ``ModbusMap().modbus_reg_map``.

        Raises:
            ValueError: If the name or address is not in the register map.
        """
        reg_map = ModbusMap().modbus_reg_map
        if isinstance(start_reg, str):
            if start_reg in reg_map:
                return ModbusMap().canonicalize_reg_key(start_reg)
        else:
            for key, value in reg_map.items():
                if value == start_reg:
                    return ModbusMap().canonicalize_reg_key(key)
        raise ValueError(
            f"Start Register {start_reg} is not recognized -- see ModbusMap.pdf in robot/$robot$/data"
        )

    def _read_feedback(self, feedback_reg_key: str) -> list:
        """Reads and decodes one feedback field off the bus.

        Args:
            feedback_reg_key: ModbusMap key for the feedback start register.

        Returns:
            List of decoded values, in bus order.
        """
        self._timing_begin_cycle()
        self._take_slot()
        feedback_data = self._communication_handler.receive_data(
            amount_dat=self._feedback_register_count(feedback_reg_key),
            start=ModbusMap().modbus_reg_map[feedback_reg_key],
        )
        decoded_feedback_data = self._command_handler.get_decoded_feedback_data(
            feedback_data, modbus_key=feedback_reg_key
        )
        self._note_transaction(
            feedback_key=feedback_reg_key, feedback=decoded_feedback_data
        )
        self._record_feedback(feedback_reg_key, decoded_feedback_data)
        return decoded_feedback_data

    def _record_feedback(self, feedback_reg_key: str, decoded_feedback_data: list):
        """Stores decoded feedback on the robot model and logs it.

        Per-joint and fingertip fields go through the robot handler, which
        populates ``hand_joints``/``force_sensors`` for object-style access.
        Scalar fields are logged directly -- the robot handler indexes its
        argument per joint and cannot consume them.

        Args:
            feedback_reg_key: ModbusMap key for the feedback start register.
            decoded_feedback_data: Decoded values from ``_read_feedback``.
        """
        if feedback_reg_key in ModbusMap().SCALAR_FEEDBACK_KEYS:
            label = ModbusMap().SCALAR_FEEDBACK_KEYS[feedback_reg_key]
            self.logger.info(f"{label}: {decoded_feedback_data[0]}")
            return
        if feedback_reg_key == ModbusMap().FAULT_FEEDBACK_KEY:
            fault = self._helper_decode_fault_record(decoded_feedback_data)
            self.logger.info(
                f"Fault: {fault['reason']} in {fault['state']}"
                + (f" on {fault['motor_name']}" if fault["motor_name"] else "")
                + f" | last command {fault['last_command']}: {fault['last_command_result']}"
            )
            return
        if feedback_reg_key in ModbusMap().MOTOR_FEEDBACK_KEYS:
            shaped = self._helper_fill_dict_from_motor_data(
                feedback_reg_key, decoded_feedback_data
            )
            self.logger.info(f"{feedback_reg_key}: {shaped}")
            return
        if feedback_reg_key == "feedback_actuator_error_reg":
            # uint32 bitfields read more clearly in hex
            errors = self._helper_fill_dict_from_feedback_data(decoded_feedback_data)
            # Only log errors with non-zero value
            non_zero_errors = {
                name: f"0x{code:08X}" for name, code in errors.items() if code != 0
            }
            if non_zero_errors:
                self.logger.info(f"{feedback_reg_key}:{non_zero_errors}")
            else:
                self.logger.info(f"{feedback_reg_key}: No errors")
            return
        self.logger.info(
            f"{feedback_reg_key}:{self._robot_handler.get_feedback_data(decoded_feedback_data, feedback_type=feedback_reg_key)}"
        )

    def _shape_feedback(self, feedback_reg_key: str, decoded_feedback_data: list):
        """Shapes decoded feedback into the return type for its field.

        Args:
            feedback_reg_key: ModbusMap key for the feedback start register.
            decoded_feedback_data: Decoded values from ``_read_feedback``.

        Returns:
            The single value for scalar fields, a dict keyed by finger for
            fingertip forces, the decoded record for the fault register, a
            dict keyed by motor name for per-motor fields, or a dict keyed by
            joint name otherwise.
        """
        if feedback_reg_key in ModbusMap().SCALAR_FEEDBACK_KEYS:
            return decoded_feedback_data[0]
        if feedback_reg_key == ModbusMap().FINGERTIP_FEEDBACK_KEY:
            return self._helper_fill_dict_from_fingertip_forces(decoded_feedback_data)
        if feedback_reg_key == ModbusMap().FAULT_FEEDBACK_KEY:
            return self._helper_decode_fault_record(decoded_feedback_data)
        if feedback_reg_key in ModbusMap().MOTOR_FEEDBACK_KEYS:
            return self._helper_fill_dict_from_motor_data(
                feedback_reg_key, decoded_feedback_data
            )
        return self._helper_fill_dict_from_feedback_data(decoded_feedback_data)

    def _get_feedback_data(self, start_reg):
        """Reads and shapes one feedback field. No user-facing routing warning."""
        if not self._check_awake():
            return

        feedback_reg_key = self._resolve_feedback_key(start_reg)
        if feedback_reg_key in ModbusMap().MOTOR_FEEDBACK_KEYS and not getattr(
            self._robot_handler.robot, "motor_names", None
        ):
            self.logger.warning(
                f"{feedback_reg_key}: no per-motor registers mapped for {self.robot_type}"
            )
            return
        decoded_feedback_data = self._read_feedback(feedback_reg_key)
        return self._shape_feedback(feedback_reg_key, decoded_feedback_data)

    def _set_get_joint_field(self, joints: dict, target_packer, feedback_reg_key: str):
        """Shared FC 0x17 path: write one target field and read matching feedback.

        Args:
            joints: Joint dict consumed by ``Robot.set_joint_targets``.
            target_packer: ``CommandHandler`` method that packs
                ``[start_reg, *values]`` for the target field.
            feedback_reg_key: ModbusMap key for the feedback start register.

        Returns:
            Dict mapping joint name to decoded feedback, False if no valid
            joint data, or None if the hand is not awake.
        """
        if not self._check_awake():
            return

        self._timing_begin_cycle()
        available_control = self._robot_handler.set_joint_targets(joints, name=True)
        if available_control == 0:
            self.logger.warning("No valid data in joint dictionary to send")
            return False

        write_cmd = target_packer(self._robot_handler.robot.hand_joints)
        write_start = write_cmd[0]
        write_values = write_cmd[1:]
        read_start = ModbusMap().modbus_reg_map[feedback_reg_key]
        read_count = self._feedback_register_count(feedback_reg_key)

        self._take_slot()
        feedback_data = self._communication_handler.send_receive_data(
            read_start, read_count, write_start, write_values
        )

        decoded = self._command_handler.get_decoded_feedback_data(
            feedback_data, modbus_key=feedback_reg_key
        )
        target_field, _attr = self._command_handler.target_field_by_feedback_key[
            feedback_reg_key
        ]
        self._note_transaction(
            target_field=target_field, feedback_key=feedback_reg_key, feedback=decoded
        )
        self._record_feedback(feedback_reg_key, decoded)
        return self._shape_feedback(feedback_reg_key, decoded)

    def _motor_name(self, index: int) -> str | None:
        """Motor name for a firmware actuator index, None for 0xFF / unknown."""
        if index == pc.MASTER_FAULT_MOTOR_NONE:
            return None
        names = getattr(self._robot_handler.robot, "motor_names", None) or []
        return names[index] if 0 <= index < len(names) else f"motor_{index}"

    def _helper_fill_dict_from_feedback_data(self, feedback_data: list):
        """Maps a decoded feedback list to a dict keyed by joint name.

        Helper function to fill a dictionary from feedback data for getters.

        Args:
            feedback_data: List of decoded feedback data, indexed in the
                same order as ``self._robot_handler.robot.joint_names``.

        Returns:
            Dictionary mapping joint name to its feedback value.
        """
        # return decoded feedback data in a dict
        feedback_data_dict = {}
        for index, value in enumerate(self._robot_handler.robot.joint_names):
            feedback_data_dict[value] = feedback_data[index]
        return feedback_data_dict

    def _helper_fill_dict_from_fingertip_forces(self, feedback_data: list) -> dict:
        """Maps decoded fingertip feedback to a dict keyed by finger name.

        Fingertip feedback is one x/y/z sample per force sensor. Axis
        count and names come from ``ModbusMap``. Order matches
        Modbus/firmware and ``robot.force_sensors`` iteration order.

        Args:
            feedback_data: Flat list of decoded force values (one triple
                per finger, in finger order).

        Returns:
            Dict mapping finger name to ``{'x': float, 'y': float, 'z':
            float}``, or an empty dict if the robot has no force sensors.
        """
        fs = self._robot_handler.robot.force_sensors
        if not fs:
            return {}
        axes = ModbusMap().FINGERTIP_AXIS_NAMES
        n_axes = ModbusMap().FINGERTIP_AXES
        out = {}
        i = 0
        for finger in fs:
            if i + n_axes - 1 < len(feedback_data):
                out[finger] = {
                    name: feedback_data[i + j] for j, name in enumerate(axes)
                }
            i += n_axes
        return out

    def _helper_decode_fault_record(self, words: list) -> dict:
        """Decodes the 5-word master status record (registers 700-704).

        Args:
            words: Raw uint16 registers 700..704.

        Returns:
            Dict with ``reason`` / ``reason_code`` / ``description`` (why the
            master entered ERROR, ``NONE`` if it is not in ERROR), ``state``
            (ActuatorState name at the time), ``motor_index`` / ``motor_name``
            (the motor blamed, None if none), ``procedure_result``,
            ``error_report`` (that motor's raw word) with ``errors`` (its
            decoded flags) and ``drv_fault_status``, and ``last_command`` /
            ``last_command_result`` / ``last_command_description``.
        """
        w = list(words) + [0] * (ModbusMap().FAULT_REGISTER_WORDS - len(words))
        reason = w[0] & 0xFF
        state = (w[0] >> 8) & 0xFF
        motor = (w[1] >> 8) & 0xFF
        procedure = w[1] & 0xFF
        error_report = (w[2] & 0xFFFF) | ((w[3] & 0xFFFF) << 16)
        command = (w[4] >> 8) & 0xFF
        result = w[4] & 0xFF
        slave = pc.decode_slave_error(error_report)
        try:
            state_name = ActuatorState(state).name
        except ValueError:
            state_name = f"UNKNOWN({state})"
        try:
            description = pc.MASTER_FAULT_MEANING[pc.MasterFault(reason)]
        except ValueError:
            description = "Unknown fault code (firmware newer than this API?)."
        try:
            result_description = pc.COMMAND_RESULT_MEANING[pc.CommandResult(result)]
        except ValueError:
            result_description = "Unknown result code."
        return {
            "reason": pc.enum_name(pc.MasterFault, reason),
            "reason_code": reason,
            "description": description,
            "state": state_name,
            "motor_index": None if motor == pc.MASTER_FAULT_MOTOR_NONE else motor,
            "motor_name": self._motor_name(motor),
            "procedure_result": pc.enum_name(pc.ProcedureResult, procedure),
            "error_report": error_report,
            "errors": slave["flags"],
            "drv_fault_status": slave["drv_fault_status"],
            "last_command": pc.command_name(command) if command else "NONE",
            "last_command_result": pc.enum_name(pc.CommandResult, result),
            "last_command_description": result_description,
        }

    def _helper_fill_dict_from_motor_data(
        self, feedback_reg_key: str, data: list
    ) -> dict:
        """Maps decoded per-motor feedback to a dict keyed by motor name.

        Args:
            feedback_reg_key: One of ``ModbusMap().MOTOR_FEEDBACK_KEYS``.
            data: Decoded values in firmware motor order.

        Returns:
            ``feedback_motor_error_reg``: motor -> raw uint32 error_report.
            ``feedback_motor_status_reg``: motor -> ``{"axis_state": name,
            "procedure_result": name}``.
            ``feedback_motor_flags_reg``: motor -> list of MotorFlags names.
        """
        names = getattr(self._robot_handler.robot, "motor_names", None) or []
        out = {}
        for i, name in enumerate(names):
            if i >= len(data):
                break
            v = data[i]
            if feedback_reg_key == "feedback_motor_status_reg":
                out[name] = {
                    "axis_state": pc.enum_name(pc.AxisState, (v >> 8) & 0xFF),
                    "procedure_result": pc.enum_name(pc.ProcedureResult, v & 0xFF),
                }
            elif feedback_reg_key == "feedback_motor_flags_reg":
                out[name] = pc.flag_names(v)
            else:
                out[name] = v
        return out

    # ------------------------------------------------------------------
    # Legacy aliases
    # ------------------------------------------------------------------

    def get_joint_forces(self):
        """Legacy alias of :meth:`get_joint_effort`.

        .. deprecated::
            Use :meth:`get_joint_effort` instead.
        """
        warnings.warn(
            "get_joint_forces() is legacy; use get_joint_effort()",
            DeprecationWarning,
            stacklevel=2,
        )
        return self.get_joint_effort()

    def set_get_joint_forces(self, joints: dict):
        """Legacy alias of :meth:`set_get_joint_effort`.

        .. deprecated::
            Use :meth:`set_get_joint_effort` instead.
        """
        warnings.warn(
            "set_get_joint_forces() is legacy; use set_get_joint_effort()",
            DeprecationWarning,
            stacklevel=2,
        )
        return self.set_get_joint_effort(joints)
