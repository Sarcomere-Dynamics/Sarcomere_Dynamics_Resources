# Data Logging

The data log records the hand's **data**: every target sent and every feedback value read, as a
table with one column per joint and quantity. It is separate from the two other logs:

| Log | Records | Turned on by |
| --- | --- | --- |
| Text log (`logging`) | What the API did, as messages | always on, `logging` in the YAML |
| Timing log (`artusapi.debug`) | How each Modbus transaction went: send slot, round trip, retries | `timing_log=` or `debug.timing` |
| **Data log** (`artusapi.data_log`) | The values: positions, velocities, effort, temperatures, fingertip forces, voltage | `data_log=` or `data_log` |

## Turning it on

```python
from artusapi import ArtusAPI

hand = ArtusAPI(config_file="robot_config.yaml", data_log=True)    # ./artus_data_logs
hand = ArtusAPI(config_file="robot_config.yaml", data_log="runs/")  # under runs/
```

Or in `robot_config.yaml`:

```yaml
data_log:
  enabled: true
  output_dir: './artus_data_logs'
  max_size_mb: 100   # size cap of data.csv; null = no cap
  backup_count: 1    # older files kept when the cap is reached
```

The constructor argument overrides the file: `data_log=False` turns logging off even when the file
turns it on. Each `ArtusAPI` writes a new `session-<date>-<time>` directory. `disconnect()` (and
Ctrl+C) writes the remaining rows and closes the files.

Nothing else changes in your code. Every call that writes targets or reads data adds a row:
`set_joint_targets`, `set_home_position`, `set_get_joint_angles` / `_speeds` / `_effort`, and the
feedback getters (`get_joint_angles`, `get_joint_speeds`, `get_joint_effort`,
`get_joint_temperatures`, `get_fingertip_forces`, `get_voltage`, `get_avg_temperature`,
`get_hand_feedback_data`).

To line the data up with your task, add an event row:

```python
hand.data_log.mark("grasp_start")
```

## Files

A session directory holds `data.csv` and `schema.json`, plus `data.1.csv` and later once the size
cap is reached (see [Size cap](#size-cap)).

### `data.csv`

Each row is one bus transaction. Four columns lead every row:

| Column | Meaning |
| --- | --- |
| `seq` | Row number within the session |
| `t_ns` | `time.perf_counter_ns()` when the transaction finished; the same clock as the timing log |
| `time_s` | Seconds since the session started |
| `event` | The label passed to `mark()`; empty on data rows |

Every other column is named `<source>.<quantity>.<channel>`:

| Part | Values |
| --- | --- |
| `source` | `target` (sent to the hand) or `feedback` (reported by the hand) |
| `quantity` | `position`, `velocity`, `effort`, `temperature`, `fingertip_force`, `voltage`, `avg_temperature` |
| `channel` | joint name (`index_flex`), fingertip sensor and axis (`thumb_z`), or `hand` |

For example `target.position.thumb_flex`, `feedback.effort.index_flex`,
`feedback.fingertip_force.thumb_z`, `feedback.voltage.hand`.

A row fills only the columns its transaction carried: a `get_joint_angles()` row fills
`feedback.position.*`, a `set_get_joint_effort()` row fills `target.effort.*` and
`feedback.effort.*`. The other cells are empty. Values read in different transactions were sampled
at different times (one communication period apart at least), so they are not merged into one row.

Values are as they are on the bus, the same values the API's getters return: positions after each
joint's rotation direction and limit clamp, effort as joint torque or force. A write that the hand
did not acknowledge is left out.

### `schema.json`

The robot (`robot_type`, `hand_type`, `joint_names`, `motor_names`), the communication frequency,
the unit of each quantity, a clock anchor (`perf_counter_ns` and `unix_time_ns` read together, to
place rows on wall-clock time) and one entry per data column:

```json
{"name": "feedback.effort.index_flex", "source": "feedback", "quantity": "effort", "channel": "index_flex", "unit": "Nm"}
```

## Same columns on every robot

The columns are generated from the connected robot's model, so every hand gets the same
quantities with its own channels:

| Robot | Joints | Fingertip sensors | Data columns |
| --- | --- | --- | --- |
| `artus_lite` | 16 | none | 114 |
| `artus_lite_plus` | 16 | 5 | 129 |
| `artus_talos` | 6 | 5 | 59 |
| `artus_scorpion` | 1 | 2 | 15 |
| `artus_dex` | 18 | none | 128 |

Units follow the robot:

| Quantity | Dex, Talos | Lite, Lite+ | Scorpion |
| --- | --- | --- | --- |
| `position` | deg | deg | mm |
| `velocity` | deg/s | deg/s | mm/s |
| `effort` | Nm | N | N |
| `temperature`, `avg_temperature` | degC | degC | degC |
| `fingertip_force` | N | N | N |
| `voltage` | V | V | V |

Analysis written against quantity names works on any hand. Read the unit from `schema.json`
rather than assuming it.

## Reading a session

With pandas:

```python
import json
import pandas as pd

session = "artus_data_logs/session-20261204-105224"
df = pd.read_csv(f"{session}/data.csv")
schema = json.load(open(f"{session}/schema.json"))

effort = df.filter(like="feedback.effort.")              # every joint's effort feedback
state = df.ffill()                                       # latest known value on every row
cols = pd.MultiIndex.from_tuples(                        # (source, quantity, channel) levels
    [tuple(c["name"].split(".")) for c in schema["columns"]]
)
```

Without pandas, `load_data_log` returns the schema and the rows as dicts, numbers parsed and empty
cells as `None`:

```python
from artusapi.data_log import load_data_log

schema, rows = load_data_log("artus_data_logs/session-20261204-105224")
```

## Size cap

`data.csv` is written only while it is under `max_size_mb` (default 100 MB). When the next row would
take it past the cap, the file is rotated and the oldest data is overwritten:

1. `data.csv` becomes `data.1.csv`, `data.1.csv` becomes `data.2.csv`, and so on up to
   `backup_count`. The file past `backup_count` is overwritten.
2. A new `data.csv` starts with the header row.

A session therefore never holds more than `(backup_count + 1) × max_size_mb`, and always holds the
most recent data. With `backup_count: 0`, `data.csv` is truncated and starts over, keeping between
none and `max_size_mb` of the latest rows. `max_size_mb: null` removes the cap.

Every file starts with the header row, so each one opens on its own. `seq` keeps counting across
files, which shows where the kept data starts. `load_data_log` reads all kept files, oldest first.
With pandas, concatenate them in the same order:

```python
from artusapi.data_log import data_files

df = pd.concat(pd.read_csv(f) for f in data_files(session))
```

At 500 Hz on a Dex, 100 MB holds about 13 minutes.

## Cost in the control loop

A row costs about 1 µs in the control loop: one clock read and one list append. A background
thread lays the rows out and writes them every 0.5 s. At 500 Hz on a Dex the file grows by about
130 kB/s.

## Next Steps: Miscellaneous Methods

[The following document describes all other methods of interacting with an ARTUS product.](/docs/guide/misc.md)
