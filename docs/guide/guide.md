# Guide to artusapi

The following document provides an introduction to the software implementation of **artusapi** and recommended practices for application development.

## Overview

> [!WARNING]
> All ARTUS products require correct **power, cabling, and safety practices**.
> Please refer to the relevant [product-specific documentation](https://github.com/Sarcomere-Dynamics/.github/blob/main/docs/hardware/quickstart.md) before attempting to use any applications involving **artusapi**.

The package exports **`ArtusAPI`**. That class is the only public entry point: construct it, then call its methods.

An application using **artusapi** begins by listing parameters that define how the host will interact with the ARTUS product, including but not limited to:

- Communication Method: The host-device communication protocol (e.g., ModbusRTU, ModbusTCP)
- Robot Type: The selected ARTUS product (e.g. ARTUS Lite, ARTUS Talos, ARTUS Scorpion)
- Hand Type: Left or Right

These parameters are set when instantiating an **ArtusAPI** object — see [Using the ArtusAPI Object](/docs/guide/usage.md). `ArtusAPI.copy_default_config(<directory>)` writes a `robot_config.yaml` template to edit, based on the packaged [`robot_config_default.yaml`](/artusapi/robot_config_default.yaml).

## API Structure

For more details on the individual modules that comprise **artusapi**, please refer to the module-specific documentation.

| File                                             | Description                                                                                                                                  |
| ------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------- |
| [`artusapi.py`](/artusapi/artusapi.py)           | Defines **ArtusAPI**, the only class applications construct and call.                                                                        |
| [`configuration.py`](/artusapi/configuration.py) | Internal YAML loading and port discovery used by **ArtusAPI**.                                                                               |

| Directory                                        | Description                                                                                                                        |
| ------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------- |
| [`commands/`](/artusapi/commands/)               | Low-level Modbus commands for invoking actions from the control board.                                                             |
| [`data_log/`](/artusapi/data_log/)               | Structured data log: targets and feedback as a CSV table, one column per joint and quantity. See [Data Logging](/docs/guide/data_logging.md). |
| [`common/`](/artusapi/common/)                   | Shared definitions used across transports: the Modbus register map (`ModbusMap.py`) and per-hand slave ID table (`SlaveIDMap.py`). |
| [`communication/`](/artusapi/communication/)     | ModbusRTU and ModbusTCP transports for host-to-hand communication                                                                  |
| [`firmware_update/`](/artusapi/firmware_update/) | Tools for updating **control board** and **actuator** firmware.                                                                    |
| [`robot/`](/artusapi/robot/)                     | Software definitions for each supported hand.                                                                                      |
| [`sensors/`](/artusapi/sensors/)                 | `ForceSensor` — the fingertip/Contactile force reading structure used by Talos, Scorpion, and Lite+.                               |

## Next steps: Usage

[Instructions on how to interact with an ARTUS product via an **ArtusAPI** object can be found in the next document](/docs/guide/usage.md)
