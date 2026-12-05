# Retrieving feedback

Call the **named getters** in the tables below. Those are the public methods: `get_joint_angles()`, `get_joint_effort()`, `get_voltage()`, and so on.

Each named getter is a thin wrapper around `get_feedback_data(start_reg)`, which still accepts a `ModbusMap` key name or register address. That low-level path is for fields that have no named getter (for example `slave_id_reg`). If you pass a field that does have a named getter, `get_feedback_data` still reads it and **warns** you to use the named method instead.

```python
from artusapi import ArtusAPI

hand = ArtusAPI(...)

# Use this
hand.get_joint_effort()

# These still work, and warn: use get_joint_effort() instead
hand.get_feedback_data("feedback_effort_start_reg")
hand.get_feedback_data(250)
```

`get_joint_angles()` always reads positions. Passing a register argument to it is ignored and warns you toward the matching named getter (for example `get_joint_effort()` if you passed 250).

The return shape depends on the field: whole-hand scalars (`get_voltage()`, `get_avg_temperature()`, `slave_id_reg`) return a single value.
`get_fingertip_forces()` returns a dict keyed by finger name with `x`/`y`/`z` values, and every other named joint getter returns a dict keyed by joint name.

An unrecognized key or address on `get_feedback_data` raises `ValueError`.

When any getter is called, the updated values are reflected under `<ArtusAPI object>._robot_handler.robot.hand_joints`; fingertip sensor readings under `<ArtusAPI object>.__robot__handler.robot.force_sensors`.
These values are identifiable by their corresponding joint labels, which may differ between products.

## Configuration Feedback

| Method                  | Description |
| ----------------------- | ----------- |
| `get_robot_wake_up()`   | Returns     |
| `get_robot_calibrate()` | Returns     |

## Global hand Feedback

| Method                  | Description                                               |               Units               |
| ----------------------- | --------------------------------------------------------- | :-------------------------------: |
| `get_robot_status()`    | Returns the hand's actuator and trajectory state          | Unitless. Refers to an enum type. |
| `get_voltage`           | Returns float representing bus supply voltage             |             **Volts**             |
| `get_avg_temperature()` | Returns float representing the hand's average temperature |            **Celsius**            |

## Per-joint Feedback

| Method                     | Description                                                                                                 |         Units          |
| -------------------------- | ----------------------------------------------------------------------------------------------------------- | :--------------------: |
| `get_joint_angles()`       | Returns dictionary mapping joint name to angular position at each joint                                     |      **degrees**       |
| `get_joint_speeds()`       | Returns dictionary mapping joint name to angular velocity at each joint                                     | **degrees per second** |
| `get_joint_effort()`       | Returns dictionary mapping joint name to effort at each joint. On fingered systems using the ARTUS BLDC protocol (Talos, Dex) this is joint torque. On ARTUS Scorpion it is force at the jaws. On ARTUS Lite it is joint force. `get_joint_forces()` is a legacy alias. | **Nm** (Talos, Dex); **N** (Scorpion, Lite) |
| `get_joint_temperatures()` | Returns dictionary mapping joint name to temperature at each joint                                          |      **Celsius**       |
| `get_fingertip_forces()`   | Returns dictionary mapping finger name to dictionary of force values retrieved from dedicated force sensors. |      **Newtons**       |
| `get_error_report()`       | Returns the hand's actuator and trajectory state                                                            |           -            |

## Next Steps: Data Logging

[The following document describes how to record targets and feedback to a CSV table, one column per joint and quantity.](/docs/guide/data_logging.md)
