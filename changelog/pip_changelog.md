# Pip Changelog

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
