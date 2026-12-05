# Pip Changelog

## 3.0.4

- Joint effort fields, methods, ModbusMap keys and range attributes use `effort` instead of `force` (`target_effort` / `get_joint_effort()` / `max_effort`; old names remain as legacy aliases)
- Joint dicts accept `target_effort` or the legacy `target_force`
- Named feedback getters are the public path; `get_feedback_data()` warns toward the matching method
- Backward compatible with 3.0.3: every renamed attribute and method keeps its old name as a legacy alias, and `ArtusConfig` / `copy_default_config` are still exported
- The `ArtusAPI.helper_*` methods and `string_to_registers` are internal; their old names still work and warn
- Fingertip force sensors, register addresses 50 / 250, and `artus_protocol_robots.py` are unchanged
- New data log: `ArtusAPI(data_log=True)` records every target and feedback value to a CSV table, one column per joint and quantity, with units in `schema.json`; `data.csv` rotates at `max_size_mb`, overwriting the oldest data (see [docs/guide/data_logging.md](../docs/guide/data_logging.md))
- See [2026-12.md](2026-12.md)

## 3.0.3

- Supports Python 3.10 and 3.11 (was 3.12 and newer), so it installs on the system Python of Ubuntu 22.04 (ROS 2 Humble) as well as Ubuntu 24.04 (ROS 2 Jazzy)
- Requires `pymodbus>=3.10.0` (was `>=3.5.0`); older pymodbus versions were accepted by the installer but could not talk to a hand
- Every bus transaction, reads included, now waits for its own send slot; `wait_for_com_freq()` is optional and its slot is used by the next transaction
- Targets can be up to one communication period old when sent; call `wait_for_com_freq()` before computing them to avoid it
- `set_home_position()` waits for its slot instead of returning `False` when called too soon
- See [2026-12.md](2026-12.md)

## 3.0.2

- Effort and speed ranges for ARTUS Dex, Talos and Scorpion now come from the protocol definitions the firmware is built from (`artusapi/common/artus_protocol_robots.py`, generated)
- Each joint carries its own `max_force` / `min_force` / `default_force` and `max_velocity` / `min_velocity` / `default_velocity`
- ARTUS Talos effort is joint torque in Nm (was fingertip force in N); ARTUS Dex ranges are joint torque in Nm
- New `effort_kind`, `effort_unit` and `speed_unit` on the robot models
- See [2026-12.md](2026-12.md)

## 3.0.1

- Serial round trip cut from about 2.3 ms to under 1 ms (new low-latency serial client)
- Rate limiter now holds the requested frequency exactly
- Added timing debug log (`timing_log=` / `debug.timing`) and optional threaded logging
- Added master fault record, per-motor diagnostics, `estop()`, and `wait=False` for `wake_up()` / `calibrate()`
- Fixed packaged default configuration lookup; user configuration file is `robot_config.yaml`
- Removed the `examples/` directory from the repository; its configuration file is no longer searched for
- See [2026-11.md](2026-11.md)

## 3.0.0

- Solidified future code development from ArtusAPI_V2 as **artusapi**
- Refactored repository to focus solely on software
- Refactored class names

## 2.0.0

- Officially published ArtusAPI_V2 to PyPI

## 1.3.14

- Added entry for artusapi for command-line interface for simple control and configuration.
- Fix communication frequency checking bug

## 1.3.15

- Fix left hand artus lite spread direction

## 1.3.16

- Communication frequency logger moved to debug

## 1.3.17

- RS485 comm hotfix where communication would not ACK and messages would be dropped

## 1.3.18

- Added RS485 to communication parameter, separating the distinction from UART (USBC), with different baudrates
- Updated UART com
