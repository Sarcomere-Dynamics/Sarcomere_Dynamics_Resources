# Using the ArtusAPI Object

An **ArtusAPI** object is a software handler for a single ARTUS robot.

An ARTUS robot is commanded to perform actions by calling the methods associated with the corresponding **ArtusAPI** object.

## Creating an **ArtusAPI** object

### Instantiation directly from a Configuration File

```py
from artusapi import ArtusAPI

artusapi = ArtusAPI(config_file=<path to configuration .yaml file>)
```

### Manual Instantiation

Instead of loading a robot configuration via a `.yaml`, the following parameters may be defined manually:

- `communication_method` — How the host device communicates with the ARTUS product: `ModbusRTU` | `ModbusTCP`
- `communication_channel_identifier` — Port or device path (for example `COM7` on Windows or `/dev/ttyUSB0` on Linux).
- `robot_type` — The required ARTUS product (`artus_lite` | `artus_lite_plus` | `artus_talos` | `artus_scorpion` | `artus_dex`).
- `hand_type` — `left` or `right`
- `communication_frequency` — Control/feedback loop rate in Hz (default in code is `30`).
- `logger` — Optional Python `logging.Logger`; if `None`, the API creates its own.
- `baudrate` — Serial baud rate (default `115200` in `ArtusAPI`; match your harness and firmware).
- `data_log` — `True` or a directory to record targets and feedback to a CSV table; see [Data Logging](/docs/guide/data_logging.md).

#### Example (ModbusRTU serial)

**By default, the ArtusAPI constructor automatically calls `connect()`, opening communication with the chosen transport.**

**Thus, the user must simply specify their chosen control mode via the `wake_up(control_type=...)` method.**

```python
from artusapi import ArtusAPI

# Instantiate a right-handed ARTUS Lite
hand = ArtusAPI(
    communication_method="ModbusRTU",
    communication_channel_identifier="/dev/ttyUSB0",
    robot_type="artus_lite",
    hand_type="right",
    communication_frequency=30,
    baudrate=115200,
)

# control_type=3 for position, 2 for velocity, or 1 for torque
hand.wake_up(control_type=3)
```

`ArtusAPI.copy_default_config(<directory>)` writes a `robot_config.yaml` template to edit. Pass that file with `ArtusAPI(config_file=...)`.

## Handling multiple instances

There may be applications where an operator wishes to command multiple ARTUS products in parallel.
Each ARTUS product has a Modbus ID that is hard-coded based on the model and handedness.

E.g., all left-handed ARTUS Lites will share the same Modbus ID, which differs from all right-handed ARTUS Lites.

Thus, to control multiple ARTUS products with a common Modbus ID, they must be identified via separate, and unique serial channels.

## Next steps: Startup Procedures

[The following document describes the next steps for performing startup procedures on the ArtusAPI object.](/docs/guide/startup.md)
