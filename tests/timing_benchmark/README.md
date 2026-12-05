# Timing benchmark and timing debug log

`timing_benchmark.py` runs a fixed-rate loop against the connected hand and reports the control
frequency the host API actually achieved. It uses the timing debug log built into `artusapi`,
which you can also turn on in your own program.

## Run the benchmark

```bash
cd tests/timing_benchmark
python3 timing_benchmark.py --rate 250 --duration 10       # read-only, the hand does not move
python3 timing_benchmark.py --sweep 100 250 500 1000       # several rates in turn
python3 timing_benchmark.py --rate 500 --mode readwrite    # THE HAND MOVES to home and is held there
```

| Mode | Per cycle | Motion |
| --- | --- | --- |
| `read` (default) | Read joint positions (FC 0x03) | None |
| `readwrite` | Write position targets and read positions in one transaction (FC 0x17) | Hand goes to its home position (all joints 0) |

Add `--assume-awake` if another program has already started the hand, so `wake_up()` is skipped.

For each rate it prints the achieved rate, period statistics, round-trip latency, how late the rate
limiter released each send, and the share of reads that returned unchanged feedback.

### With and without the data log

The [data log](/docs/guide/data_logging.md) is on during the benchmark, so the achieved rate is
the rate with every target and feedback value written to `data.csv`. Each rate's line reports the
rows it wrote, and the rate's start and end are marked in the `event` column. Run again with
`--no-data-log` for the baseline and compare the two:

```bash
python3 timing_benchmark.py --sweep 100 250 500                  # data log on
python3 timing_benchmark.py --sweep 100 250 500 --no-data-log    # baseline
```

`--data-log-dir <dir>` writes the data log there instead of `./artus_data_logs`.

## Turn the timing log on in your own code

Either in the constructor:

```python
api = ArtusAPI(timing_log=True)  # new session directory under ./artus_timing_logs
api = ArtusAPI(timing_log="/data/run_42")  # under that directory instead
```

or in `robot_config.yaml`:

```yaml
debug:
  timing:
    enabled: true
    output_dir: './artus_timing_logs'
    record_payloads: true   # false = timing only, no targets/feedback
```

It is off by default. While on, `api.timing` is the recorder:

```python
api.timing.mark("episode_start", episode=3)  # your own event on the same clock
print(api.timing.format_summary())  # also logged by api.disconnect()
```

`api.disconnect()` writes the remaining records and closes the log.

## What is recorded

Each run writes `session-<date>-<time>/` with three files:

- `meta.json`: robot type, hand, joint-name order, configured frequency, a description of every
  field, and a clock anchor (one `perf_counter_ns` / Unix-time pair) for lining the log up with
  cameras or other sensors.
- `timing.jsonl`: one JSON object per Modbus transaction, plus one per `mark()` event.
- `artus.log`: the package's text log for the session. The first column of each line is the
  `perf_counter_ns` reading when the message was logged, the same clock as the timing records.
  It is not written if you pass your own `logger` to `ArtusAPI`.

Timestamps are `time.perf_counter_ns()` readings, in the order a transaction passes them:

| Field | Taken when |
| --- | --- |
| `t_call` | the API method was entered |
| `t_wait`, `t_deadline`, `t_release` | the rate limiter was entered, its scheduled slot, and when it returned |
| `t_tx` | the request was handed to the Modbus client |
| `t_rx` | the reply came back (after any retries) |
| `t_done` | decoding finished |

Derived from those: `period_ns` (send-to-send time within one stream), `rtt_ns`, `lateness_ns`,
`pack_ns`, `decode_ns`, plus `overrun`, `attempts`, `ok` and `error`.

With `record_payloads` on, each record also carries `targets` (joint targets in joint order),
`feedback` (decoded, in bus order) and the raw `write_values` / `read_values` registers.

`fb_repeat` is true when a read returned exactly the registers of the previous read of the same
block. The hand refreshes its feedback at a fixed rate, so reading faster than that returns the same
sample again. `hand_ts_us` and `hand_fb_seq` are reserved for a hand-side timestamp and are always
null for now.

Load a session with:

```python
from artusapi.debug import load_timing_log

meta, records = load_timing_log("artus_timing_logs/session-20261127-172457")
```

or directly with pandas: `pd.read_json(".../timing.jsonl", lines=True)`.

## Notes

- While a timing session is recording, log output runs on a background thread
  (`artusapi/debug/log_setup.py`): a log call in your loop queues the message, and the thread
  writes it to the console and to `artus.log`. Log lines can then appear slightly after your own
  `print()` output. Outside a session, logging is written directly and stays in order; set
  `logging.threaded: true` in the YAML to use the thread all the time.
- One API call can issue several transactions. `set_joint_targets` with angle, velocity and force
  sends three writes, each in its own rate-limiter slot; they share a `cycle_id`.
- Read calls (`get_joint_angles`, ...) wait for a send slot themselves, like the writes. A
  preceding `api.wait_for_com_freq()` is not needed; if it is there, the read uses that slot
  and does not wait again.
- An `overrun` means the caller arrived a full period or more after its slot. A loop that cannot
  keep up and a pause between commands both show up this way.
