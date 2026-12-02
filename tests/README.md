# ArtusAPI internal tests

The `test_*.py` files use **mocks only** (no serial, no hand). They are meant for local or CI use.

Three folders are different. They need a connected hand, are run by hand, and are not picked up by the
commands below:

- [`timing_benchmark/`](timing_benchmark/): measures the control frequency achieved. See its
  [README](timing_benchmark/README.md).
- [`dex_demo/`](dex_demo/): cycles an ARTUS Dex through the poses in `data/hand_poses/`. **The hand
  moves.** Run with `python3 tests/dex_demo/dex_demo.py`; Ctrl+C puts the hand to sleep and exits.
- [`dex_tracking/`](dex_tracking/): streams a sine motion to an ARTUS Dex and records how well the
  hand follows it. **The hand moves. Only run it on a hand that has been fully calibrated and is in
  sleep mode.** See below.

## Dex command-tracking test

**Only for a hand that has been fully calibrated and is in sleep mode.** The script refuses to start
if the hand is not asleep; it cannot check the calibration.

```bash
cd tests/dex_tracking
python3 dex_tracking.py --motion-freq 0.5 --stream-freq 100               # one run
python3 dex_tracking.py --motion-freq 0.25 0.5 1 2 --stream-freq 50 100 250   # every combination
```

On each selected finger, d3 (`<finger>_flex`) and d2 (`<finger>_d2`) follow a sine wave in opposite
directions between 0 and 90 degrees: d3 at 0 when d2 is at 90, and the other way round. The thumb is never moved: its joints are held at
the angles read right after wake-up. The finger spreads and the wrist are held at 0.

| Flag | Meaning | Default |
| --- | --- | --- |
| `--motion-freq` | Frequency of the joint motion in Hz (one 0-90-0 swing per period); several values allowed | 0.5 |
| `--stream-freq` | Frequency of the command stream on the bus in Hz; several values allowed | 100 |
| `--duration` | Seconds per run, rounded up to whole motion periods | 10 |
| `--fingers` | Any of `index middle ring pinky` | all four |
| `--min-angle`, `--max-angle` | Range of the swing in degrees | 0, 90 |
| `--velocity`, `--effort` | Limits sent to the joints (deg/s, Nm) | each joint's maximum |
| `--wake-wait` | Seconds of silence on the bus after the start (wake-up) command | 5 |
| `--start-wait` | Seconds between sending the start pose and the first stream | 5 |
| `--readwrite` | Write targets and read positions in one FC 0x17 transaction; only for a hand known to answer it | off |
| `--position-only` | No speed, effort or temperature reads | off |
| `--timing-log` | Also record the per-transaction timing debug log | off |
| `--yes` | Skip the confirmation prompt | off |

Each cycle writes the position targets (FC 0x10) and reads the positions (FC 0x03), then reads speed
or effort in turn, and temperature once a second. Every transaction takes one send slot in the API, so
the script runs the bus at `--stream-freq` times the transactions per cycle (3; one less with
`--position-only`, one less with `--readwrite`) and the summary reports it as `bus_hz`. The position
read therefore goes out one bus slot after the write. Each run writes two files into
`dex_tracking_logs/session-<date>-<time>/`:

- `motion_<f>Hz_stream_<f>Hz.csv`: one row per cycle. `t_cmd_s` is the send slot the target was
  computed for, `t_rx_s` when the position reply arrived, `t_aux_s` when the second read arrived.
  Then `<joint>_target`, `_position`, `_speed`, `_effort` and `_temperature` for all 18 joints; the
  last three are filled only in the cycles that read them.
- `motion_<f>Hz_stream_<f>Hz.json`: the hand's status and fault record after the run, achieved stream rate, overruns, failed transactions and, per
  moving joint, RMS and peak error, gain and lag at the motion frequency, and the peak speed, effort
  and temperature.

Positions are whole degrees on the bus and the hand refreshes its feedback every 4 ms, so the lag
includes up to that much plus the bus round trip.

The script sends the start command without polling, leaves the bus quiet for `--wake-wait`, then
waits for `ACTUATOR_ACTIVE` and checks that the hand reached the start pose
before it streams. If either fails it prints the hand's status, fault record and motor diagnostics
and stops.

## Run from repository root

```bash
cd /path/to/Sarcomere_Dynamics_Resources
python3 -m unittest discover -s tests -t . -p "test_*.py" -v
```

With pytest (optional):

```bash
pip install pytest
python3 -m pytest tests -v
```
