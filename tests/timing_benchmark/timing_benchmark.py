"""
Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023–2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

"""Measures the control frequency the host API actually achieves.

Runs a fixed-rate loop against the connected hand with the timing debug log
on, then prints the achieved rate, period jitter, round-trip latency and how
often the hand returned unchanged feedback. The full per-transaction log is
left in the session directory printed at the start.

The data log (artusapi.data_log) is on as well, so the rate measured is the
rate with every target and feedback value being written to data.csv. Run
once more with --no-data-log for the baseline without it.

Modes:
    read       Read joint positions every cycle (FC 0x03). Sends no targets,
               so the hand does not move. Default.
    readwrite  Write position targets and read positions in one transaction
               every cycle (FC 0x17). THE HAND MOVES to its home position
               (all joints 0) and is held there.

Examples:
    python3 timing_benchmark.py --rate 250 --duration 10
    python3 timing_benchmark.py --rate 500 --mode readwrite
    python3 timing_benchmark.py --sweep 100 250 500 1000
    python3 timing_benchmark.py --rate 500 --no-data-log
"""
# ------------------------------------------------------------------------------
# ---------------------------- Import Libraries --------------------------------
# ------------------------------------------------------------------------------
import argparse
import os
import sys
import time

PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)
# first on the path: the repository's artusapi, not a pip-installed copy
sys.path.insert(0, PROJECT_ROOT)

from artusapi import ArtusAPI
from artusapi.common.rate_limiter import RateLimiter


def run(api: ArtusAPI, rate_hz: float, duration_s: float, mode: str) -> None:
    """Runs one fixed-rate loop and logs its timing summary.

    Args:
        api: Connected, awake API instance with the timing log on.
        rate_hz: Loop rate to ask for.
        duration_s: How long to run.
        mode: 'read' or 'readwrite'.
    """
    api._communication_period = 1 / rate_hz
    api._rate_limiter = RateLimiter(api._communication_period)
    home = {name: {"target_angle": 0} for name in api._robot_handler.robot.hand_joints}

    api.timing.reset_summary()
    api.timing.mark(
        "benchmark_start", rate_hz=rate_hz, mode=mode, duration_s=duration_s
    )
    data_log = api.data_log
    if data_log is not None:
        data_log.mark(f"benchmark_start {rate_hz:g} Hz {mode}")
        rows_before = data_log.row_count
    cycles = 0
    start = time.perf_counter()
    while time.perf_counter() - start < duration_s:
        if mode == "readwrite":
            api.set_get_joint_angles(home)  # waits for its send slot itself
        else:
            api.get_joint_angles()  # so does a read
        cycles += 1
    elapsed = time.perf_counter() - start
    api.timing.mark("benchmark_end", rate_hz=rate_hz, cycles=cycles)
    if data_log is not None:
        data_rows = data_log.row_count - rows_before
        data_log.mark(f"benchmark_end {rate_hz:g} Hz {mode}")

    data_note = (
        f", data log on: {data_rows} rows" if data_log is not None else ", data log off"
    )
    print(
        f"\nasked {rate_hz:g} Hz ({mode}{data_note}): {cycles} cycles in "
        f"{elapsed:.2f} s = {cycles / elapsed:.1f} Hz"
    )
    print(api.timing.format_summary())


def main() -> None:
    """Parses the arguments, runs the benchmark and prints the summary."""
    parser = argparse.ArgumentParser(
        description="Measures the control frequency the host API actually achieves."
    )
    parser.add_argument("--rate", type=float, default=250, help="loop rate in Hz")
    parser.add_argument(
        "--sweep", type=float, nargs="+", help="run several rates in turn"
    )
    parser.add_argument("--duration", type=float, default=5, help="seconds per rate")
    parser.add_argument("--mode", choices=("read", "readwrite"), default="read")
    parser.add_argument("--config", default=None, help="robot_config.yaml to use")
    parser.add_argument("--log-dir", default=None, help="directory for the timing log")
    parser.add_argument(
        "--data-log-dir", default=None, help="directory for the data log"
    )
    parser.add_argument(
        "--no-data-log",
        action="store_true",
        help="run without the data log, for a baseline to compare against",
    )
    parser.add_argument(
        "--assume-awake",
        action="store_true",
        help="skip wake_up(): the hand was already started by another program",
    )
    args = parser.parse_args()
    rates = args.sweep or [args.rate]

    api = ArtusAPI(
        config_file=args.config,
        communication_frequency=rates[0],
        timing_log=args.log_dir or True,
        data_log=False if args.no_data_log else (args.data_log_dir or True),
    )
    try:
        if args.assume_awake:
            api.awake = True
        else:
            api.wake_up()
        for rate in rates:
            run(api, rate, args.duration, args.mode)
        print(f"\nFull log: {api.timing.output_dir}")
        if api.data_log is not None:
            print(f"Data log: {api.data_log.output_dir}")
    finally:
        api.disconnect()


if __name__ == "__main__":
    main()
