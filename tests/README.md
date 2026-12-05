# ArtusAPI internal tests

The `test_*.py` files use **mocks only** (no serial, no hand). They are meant for local or CI use.

Three folders are different. They need a connected hand, are run by hand, and are not picked up by the
commands below:

- [`timing_benchmark/`](timing_benchmark/): measures the control frequency achieved. See its
  [README](timing_benchmark/README.md).
- [`dex_demo/`](dex_demo/): cycles an ARTUS Dex through the poses in `data/hand_poses/`. **The hand
  moves.** Run with `python3 tests/dex_demo/dex_demo.py`; Ctrl+C puts the hand to sleep and exits.
- [`dex_tracking/`](dex_tracking/): streams a sine motion to an ARTUS Dex and records how well the
  hand follows it, moves the joints at constant speeds and fits their friction, or holds the fingers
  while you push on them and logs the external torque. **The hand moves. Only run it on a hand that has been fully calibrated and is in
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
| `--ramp-velocity` | Constant-speed runs at these velocities (deg/s) instead of the sine; see [Joint friction](#joint-friction-ramp-runs) | off |
| `--ramp-cycles` | Up-and-down strokes per ramp run | 3 |
| `--fit-margin` | Ramp runs: degrees kept clear of each end when averaging speed and effort | 10 |
| `--hold` | Hold the fingers for this many seconds instead of moving them; see [Push test](#push-test-hold-runs) | off (15 when given alone) |
| `--hold-angle` | Hold runs: d3 angle held, d2 at its mirror image | 45 |
| `--friction` | Hold runs, required: a ramp session's `friction.json` | none |
| `--min-angle`, `--max-angle` | Range of the swing in degrees | 0, 90 (ramp runs 10, 80) |
| `--velocity` | Velocity limit of the moving joints in sine runs (deg/s) | each joint's maximum |
| `--effort` | Torque limit of the moving fingers' flex and d2 (Nm); the thumb and wrist keep their maximum | each joint's maximum (hold runs 0.35) |
| `--wake-wait` | Seconds of silence on the bus after the start (wake-up) command | 5 |
| `--start-wait` | Seconds between sending the start pose and the first stream | 5 |
| `--readwrite` | Write targets and read positions in one FC 0x17 transaction; only for a hand known to answer it | off |
| `--position-only` | No speed, effort or temperature reads | off |
| `--timing-log` | Also record the per-transaction timing debug log | off |
| `--no-data-log` | Do not record the [data log](/docs/guide/data_logging.md) | data log on |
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

The session also holds a `session-<date>-<time>/` data-log directory with `data.csv` and
`schema.json` ([Data Logging](/docs/guide/data_logging.md)). It covers the whole session, start-up
included: every target sent and every value read, one column per joint and quantity
(`target.position.index_flex`, `feedback.effort.index_flex`, ...), with each row's
`perf_counter_ns` time. The `event` column marks `<run> start` and `<run> end` for every run, and
each run's JSON has a `data_log` entry with the `first_seq` / `last_seq` rows it covers. The
per-run CSV above stays the input for the tracking figures; the data log has the same layout on every
ARTUS robot and carries the setup and the reads the per-run CSV leaves out.

Positions are whole degrees on the bus and the hand refreshes its feedback every 4 ms, so the lag
includes up to that much plus the bus round trip.

The script sends the start command without polling, leaves the bus quiet for `--wake-wait`, then
waits for `ACTUATOR_ACTIVE` and checks that the hand reached the start pose
before it streams. If either fails it prints the hand's status, fault record and motor diagnostics
and stops.

**Ctrl+C:** the first press ends the run in progress, sends the fingers home at 150 deg/s and then
puts the hand to sleep; the files of the finished runs are kept. A second press puts the hand to
sleep at once, where it is (ArtusAPI's own handler).

**Velocity and torque limits:** in position control the Dex firmware turns each joint's
`target_velocity` and `target_effort` into motor speed and current caps. On the d3 differential the
spread's limit adds to the flex's: the flex motors get rf·(v_flex ± v_spread) and
τ_flex/(2rf+re) ± τ_spread/2rf, and every motor of the group gets the largest. So the script sets the
spread of every moving finger to 0, and the flex limit comes out at exactly the requested value.
Limits always go out in their own write before the positions they apply to, because
`set_joint_targets` writes position first.

### Joint friction (ramp runs)

```bash
python3 dex_tracking.py --ramp-velocity 25 50 100 200 400
```

Each `--ramp-velocity` value is one run. The joints' velocity limit is set to it and the target steps
between `--min-angle` and `--max-angle` (default 10 and 80, short of the end stops), so the firmware
drives every stroke at that speed. d2 moves as the mirror image of d3, as in the sine runs.

- **Strokes end on arrival, not on a timer.** The target steps back only after every moving joint has
  read within 3° of its target and rested 0.5 s. A stroke that has not arrived after twice its
  expected travel time plus 1.5 s ends anyway and is counted as timed out.
- **Overshoot guard.** The firmware caps the speed but plans no deceleration, so at a high velocity a
  joint can run past its target toward the end stop. Every cycle checks how far each joint is past
  its target; beyond 5° the run is aborted, the joints return to the start pose at 150 deg/s and the
  sweep stops. Velocities run slowest first, so the sweep stops before the faster ones.
- **What is measured.** Per joint and direction, the mean speed and effort of the samples more than
  `--fit-margin` degrees from either end (20° to 70° by default): no rests, reversals or end stops.
  Both strokes cross the same angles, so gravity and spring loads are equal both ways. Half the
  up/down effort difference is the loss, `Fc + B·w`; half the sum is the offset.
- **Fit.** After the last run, a line through the loss at every velocity gives B (slope) and Fc
  (intercept) per joint, printed and written to `friction.json` in the session (B also in Nm·s/rad).
  Use at least two velocities, better four or more. At high velocities the mid-stroke window is
  short (about 6 effort samples per stroke at 400 deg/s); raise `--ramp-cycles` there.

Ramp runs write `ramp_<v>dps_stream_<f>Hz.csv` and `.json` in the same layout as the sine runs. The
JSON gives per joint `up_speed`, `up_effort`, `down_speed`, `down_effort`, their `_sd`, the sample
counts and `overshoot_deg`, and per run `strokes`, `stroke_timeouts` and `aborted`.

### Push test (hold runs)

```bash
python3 dex_tracking.py --hold --friction dex_tracking_logs/session-<date>-<time>/friction.json
```

The hand stays in position control with the fingers' flex at `--hold-angle` (45°) and d2 at its mirror
image. The flex and d2 torque limit is `--effort` (0.35 Nm). When the start pose is reached the script
prints `PUSH ON THE FINGERS NOW` and holds for `--hold` seconds (15); push on the fingers. A joint
pushed past its limit gives way, and comes back at 150 deg/s when released. Ctrl+C ends it early as
usual.

The run writes `hold_<s>s_stream_<f>Hz.csv` and `.json`. Next to `<joint>_effort` (the joint torque the
firmware estimates from motor current) the CSV has, for every joint in the friction file:

- `<joint>_friction`: the friction loss at the speed read in the cycle before:
  `Fc·tanh(ω / 5 deg/s) + B·ω`. The tanh stands in for sign(ω), so speed noise at rest does not flip it.
- `<joint>_external`: `effort − friction`. This is the torque the joint holds against everything outside
  its own friction: your push plus gravity and spring loads (about ±0.05 Nm in the ramp session). It
  opposes the push, so pushing a finger toward smaller angles reads positive. A joint pushed back past
  its limit reads the limit plus the friction the push also overcomes.

At rest, friction can hold anywhere between −Fc and +Fc and cannot be known from the speed, so
`external` is uncertain by up to ±Fc (about ±0.09 Nm on flex) while the joint is not moving. The JSON
gives per joint `max_push_deg`, `effort_min` / `effort_max` and `external_min` / `external_max`, and
the B and Fc used. The data log's `data.csv` has the effort (`feedback.effort.<joint>`) but not the
external estimate, which is computed by this script only.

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
