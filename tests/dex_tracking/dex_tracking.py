"""
Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023–2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

"""ARTUS Dex command-tracking test.

Measures how well the hand follows a stream of position targets at a chosen
streaming (communication) frequency and a chosen motion frequency.

    ************************************************************************
    *  PREREQUISITES: ONLY RUN THIS SCRIPT ON A HAND THAT                  *
    *    1. HAS BEEN FULLY CALIBRATED, and                                 *
    *    2. IS IN SLEEP MODE (ACTUATOR_SLEEP) when the script starts.      *
    *  The script refuses to start if the hand is not asleep. It cannot    *
    *  check the calibration: that is on you.                              *
    *  THE HAND MOVES. Keep the fingers clear of obstacles.                *
    ************************************************************************

Motion: on every selected finger the d3 joint (`<finger>_flex`) and the d2
joint (`<finger>_d2`) follow a sine wave in opposite directions between
--min-angle and --max-angle (default 0 and 90 degrees): when d3 is at 0, d2 is
at 90, and the other way round. THE THUMB IS NEVER MOVED: its four joints are
held at the angles read right after wake-up. The finger spreads and the wrist
are held at 0.

Every transaction takes one send slot of the API's rate limiter, so the script
sets the bus rate to --stream-freq times the transactions per cycle (1 to 3)
and the cycle repeats at --stream-freq.

Each cycle of the stream, at --stream-freq:
    1. the position targets are written (FC 0x10) and the joint positions
       read back (FC 0x03). With --readwrite both go in one FC 0x17
       transaction instead; use it only on a hand known to answer FC 0x17;
    2. one more read fetches speed or effort in turn, and temperature once a
       second (leave this out with --position-only).

Several values of --motion-freq and --stream-freq run every combination in
turn. Each run writes one CSV (a row per cycle) and one JSON summary into a
new session directory under --output-dir.

Examples:
    python3 dex_tracking.py --motion-freq 0.5 --stream-freq 100
    python3 dex_tracking.py --motion-freq 0.25 0.5 1 2 --stream-freq 50 100 250
    python3 dex_tracking.py --motion-freq 1 --stream-freq 500 --position-only
    python3 dex_tracking.py --fingers index --max-angle 60 --duration 20

Ctrl+C puts the hand to sleep and exits; the rows recorded so far are saved.
"""
# ------------------------------------------------------------------------------
# ---------------------------- Import Libraries --------------------------------
# ------------------------------------------------------------------------------
import argparse
import csv
import json
import logging
import math
import os
import sys
import time

PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)
# first on the path: the repository's artusapi, not a pip-installed copy
sys.path.insert(0, PROJECT_ROOT)

from pymodbus.exceptions import ModbusException

from artusapi import ArtusAPI
from artusapi.common.rate_limiter import RateLimiter

# ------------------------------------------------------------------------------
# ------------------------------- Parameters -----------------------------------
# ------------------------------------------------------------------------------
FINGERS = ("index", "middle", "ring", "pinky")  # the thumb is never moved
SETUP_VELOCITY = 150  # deg/s, for the moves to the start pose and back to open
SETUP_SETTLE_S = 2.0  # seconds allowed for the move back to open at the end
PAUSE_BETWEEN_RUNS_S = 1.0
TEMPERATURE_PERIOD_S = 1.0  # temperature is read this often during a stream
MAX_CONSECUTIVE_FAILURES = 3
ACTIVE_TIMEOUT_S = 10.0  # the firmware takes targets only in ACTUATOR_ACTIVE
START_POSE_TOLERANCE = 10  # degrees; further off and the hand is not following

# feedback field -> the ArtusAPI getter that reads it
AUX_READERS = {
    "speed": "get_joint_speeds",
    "effort": "get_joint_forces",
    "temperature": "get_joint_temperatures",
}

PREREQUISITES = """
========================================================================
  ARTUS Dex command-tracking test

  ONLY RUN THIS ON A HAND THAT
    1. HAS BEEN FULLY CALIBRATED, and
    2. IS IN SLEEP MODE right now.

  THE HAND WILL MOVE: d3 (flex) and d2 of the selected fingers swing
  between {lo:g} and {hi:g} degrees. Keep the fingers clear.
========================================================================
"""


# ------------------------------------------------------------------------------
# -------------------------------- Motion --------------------------------------
# ------------------------------------------------------------------------------
def motion_profile(t: float, motion_hz: float, lo: float, hi: float) -> tuple:
    """Returns the d3 and d2 targets at time t.

    d3 is a sine wave that starts at lo and reaches hi half a period later;
    d2 is its mirror image, so d3 + d2 == lo + hi at every instant.

    Args:
        t: Seconds since the start of the run.
        motion_hz: Frequency of the joint motion.
        lo: Lowest angle of the swing, in degrees.
        hi: Highest angle of the swing, in degrees.

    Returns:
        (d3_angle, d2_angle), whole degrees (positions are int8 on the bus).
    """
    d3 = round(lo + (hi - lo) * 0.5 * (1 - math.cos(2 * math.pi * motion_hz * t)))
    return d3, round(lo + hi) - d3


def fit_sine(times: list, values: list, freq_hz: float) -> tuple:
    """Fits values = mean + R*cos(2*pi*f*t - phase) by projection.

    Args:
        times: Sample times in seconds, covering whole periods.
        values: Samples.
        freq_hz: Frequency to fit.

    Returns:
        (R, phase in radians). A larger phase means a later signal.
    """
    n = len(values)
    mean = sum(values) / n
    w = 2 * math.pi * freq_hz
    a = 2 / n * sum((v - mean) * math.cos(w * t) for t, v in zip(times, values))
    b = 2 / n * sum((v - mean) * math.sin(w * t) for t, v in zip(times, values))
    return math.hypot(a, b), math.atan2(b, a)


# ------------------------------------------------------------------------------
# -------------------------------- One run -------------------------------------
# ------------------------------------------------------------------------------
def run_stream(api, d3_joints, d2_joints, motion_hz, stream_hz, args) -> dict:
    """Streams the motion at one motion/stream frequency pair and records it.

    Args:
        api: Connected, awake ArtusAPI at the start pose.
        d3_joints: Names of the d3 (flex) joints to move.
        d2_joints: Names of the d2 joints to move.
        motion_hz: Frequency of the joint motion.
        stream_hz: Frequency of the command stream.
        args: Parsed command-line arguments.

    Returns:
        Dict with the recorded 'rows', the run timing and 'interrupted'.
    """
    lo, hi = args.min_angle, args.max_angle
    # whole motion periods, so the run ends back at the start pose
    periods = max(1, math.ceil(args.duration * motion_hz - 1e-9))
    total_s = periods / motion_hz

    # Every transaction takes one send slot in the API. A cycle is the write,
    # the position read and the extra read, so the bus runs that many times
    # faster than the stream and the cycle still repeats at stream_hz.
    slots_per_cycle = 1 if args.readwrite else 2
    if not args.position_only:
        slots_per_cycle += 1
    api._communication_period = 1 / (stream_hz * slots_per_cycle)
    limiter = api._rate_limiter = RateLimiter(api._communication_period)

    targets = {name: {"target_angle": 0} for name in d3_joints + d2_joints}
    aux_cycle = ("speed", "effort")
    rows = []
    failures = consecutive = 0
    last_temperature_s = -TEMPERATURE_PERIOD_S
    interrupted = False
    t0_ns = None
    cycle = 0

    try:
        while True:
            # The write waits for its send slot inside the API, so the target
            # is computed for the time that slot is released, not for now. The
            # reads after it each wait for the next slot.
            now_ns = time.perf_counter_ns()
            deadline_ns = limiter.deadline_ns
            send_ns = now_ns if deadline_ns is None else max(now_ns, deadline_ns)
            if t0_ns is None:
                t0_ns = send_ns
            t_cmd = (send_ns - t0_ns) / 1e9
            finished = t_cmd >= total_s
            d3, d2 = motion_profile(0.0 if finished else t_cmd, motion_hz, lo, hi)
            for name in d3_joints:
                targets[name]["target_angle"] = d3
            for name in d2_joints:
                targets[name]["target_angle"] = d2

            angles = aux_name = aux = t_aux = None
            try:
                if args.readwrite:
                    angles = api.set_get_joint_angles(targets) or None
                else:
                    api.set_joint_targets(targets)
                    angles = api.get_joint_angles() or None
                t_rx = (time.perf_counter_ns() - t0_ns) / 1e9
                if not args.position_only and not finished:
                    if t_rx - last_temperature_s >= TEMPERATURE_PERIOD_S:
                        aux_name = "temperature"
                        last_temperature_s = t_rx
                    else:
                        aux_name = aux_cycle[cycle % len(aux_cycle)]
                    aux = getattr(api, AUX_READERS[aux_name])() or None
                    t_aux = (time.perf_counter_ns() - t0_ns) / 1e9
                consecutive = 0
            except Exception as error:  # a failed transaction must not end the run
                t_rx = (time.perf_counter_ns() - t0_ns) / 1e9
                failures += 1
                consecutive += 1
                if consecutive >= MAX_CONSECUTIVE_FAILURES:
                    raise RuntimeError(
                        f"{consecutive} transactions failed in a row: {error}"
                    ) from error

            rows.append((cycle, t_cmd, t_rx, d3, d2, angles, aux_name, t_aux, aux))
            cycle += 1
            if finished:  # the last row re-sends the start pose
                break
    except KeyboardInterrupt:
        # ArtusAPI's SIGINT handler has already slept and disconnected the hand
        interrupted = True

    elapsed_s = rows[-1][2] if rows else 0.0
    return {
        "rows": rows,
        "motion_hz": motion_hz,
        "stream_hz": stream_hz,
        "bus_hz": stream_hz * slots_per_cycle,
        "transaction": "readwrite (FC 0x17)"
        if args.readwrite
        else "write (FC 0x10) then read (FC 0x03)",
        "periods": periods,
        "total_s": total_s,
        "achieved_hz": (len(rows) - 1) / elapsed_s if len(rows) > 1 else 0.0,
        "overruns": limiter.overruns,
        "failures": failures,
        "interrupted": interrupted,
    }


# ------------------------------------------------------------------------------
# ------------------------------ Output ----------------------------------------
# ------------------------------------------------------------------------------
def write_csv(path, run, joint_names, d3_joints, d2_joints, static) -> None:
    """Writes one row per stream cycle.

    Columns: cycle, t_cmd_s (send slot the target was computed for), t_rx_s
    (position reply received), t_aux_s (second read received), then for every
    joint <joint>_target / _position / _speed / _effort / _temperature. Speed,
    effort and temperature are filled only in the cycles that read them.

    Args:
        path: CSV file to write.
        run: Result of run_stream.
        joint_names: All joint names of the hand, in bus order.
        d3_joints: Names of the moving d3 joints.
        d2_joints: Names of the moving d2 joints.
        static: Held target angle of every joint that does not move.
    """
    fields = ("target", "position", "speed", "effort", "temperature")
    header = ["cycle", "t_cmd_s", "t_rx_s", "t_aux_s"]
    header += [f"{name}_{field}" for name in joint_names for field in fields]
    with open(path, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(header)
        for cycle, t_cmd, t_rx, d3, d2, angles, aux_name, t_aux, aux in run["rows"]:
            row = [cycle, f"{t_cmd:.6f}", f"{t_rx:.6f}"]
            row.append("" if t_aux is None else f"{t_aux:.6f}")
            for name in joint_names:
                target = (
                    d3
                    if name in d3_joints
                    else d2
                    if name in d2_joints
                    else static[name]
                )
                row.append(target)
                row.append("" if angles is None else angles[name])
                for field in fields[2:]:
                    row.append(aux[name] if aux and aux_name == field else "")
            writer.writerow(row)


def summarise(run, d3_joints, d2_joints, units) -> dict:
    """Computes the tracking figures of one run.

    Per moving joint: RMS and peak error between the target and the position
    read in the same cycle, and the gain and lag of the position against the
    target at the motion frequency (a sine fit; the first motion period is
    left out when there is more than one). The lag includes the bus round
    trip and the hand's 4 ms feedback refresh.

    Args:
        run: Result of run_stream.
        d3_joints: Names of the moving d3 joints.
        d2_joints: Names of the moving d2 joints.
        units: Dict with the 'speed' and 'effort' unit strings.

    Returns:
        JSON-serialisable summary.
    """
    motion_hz = run["motion_hz"]
    skip_s = 1 / motion_hz if run["periods"] > 1 else 0.0
    rows = [r for r in run["rows"] if r[5] is not None and r[1] < run["total_s"]]
    fit_rows = [r for r in rows if r[1] >= skip_s]
    joints = {}
    for name in d3_joints + d2_joints:
        column = 3 if name in d3_joints else 4
        entry = {}
        if rows:
            errors = [r[5][name] - r[column] for r in rows]
            entry["rms_error_deg"] = math.sqrt(sum(e * e for e in errors) / len(errors))
            entry["max_error_deg"] = max(abs(e) for e in errors)
        if len(fit_rows) >= 8:
            cmd_r, cmd_phase = fit_sine(
                [r[1] for r in fit_rows], [r[column] for r in fit_rows], motion_hz
            )
            fb_r, fb_phase = fit_sine(
                [r[2] for r in fit_rows], [r[5][name] for r in fit_rows], motion_hz
            )
            lag = (fb_phase - cmd_phase + math.pi) % (2 * math.pi) - math.pi
            entry["gain"] = fb_r / cmd_r if cmd_r else None
            entry["lag_deg"] = math.degrees(lag)
            entry["lag_ms"] = lag / (2 * math.pi * motion_hz) * 1000
        for field in AUX_READERS:
            values = [abs(r[8][name]) for r in run["rows"] if r[8] and r[6] == field]
            if values:
                entry[f"max_abs_{field}"] = max(values)
        joints[name] = entry
    summary = {key: value for key, value in run.items() if key != "rows"}
    summary.update(cycles=len(run["rows"]), units=units, joints=joints)
    return summary


def print_summary(summary) -> None:
    """Prints the summary of one run as a small table."""
    print(
        f"\nmotion {summary['motion_hz']:g} Hz, stream {summary['stream_hz']:g} Hz: "
        f"{summary['cycles']} cycles, achieved {summary['achieved_hz']:.1f} Hz, "
        f"{summary['overruns']} overruns, {summary['failures']} failed transactions"
        f"\n  per cycle: {summary['transaction']}"
    )
    print(f"  {'joint':<12}{'rms err':>9}{'max err':>9}{'gain':>7}{'lag':>9}{'lag':>9}")
    print(f"  {'':<12}{'[deg]':>9}{'[deg]':>9}{'':>7}{'[deg]':>9}{'[ms]':>9}")
    columns = (
        ("rms_error_deg", 9, ".2f"),
        ("max_error_deg", 9, ".0f"),
        ("gain", 7, ".2f"),
        ("lag_deg", 9, ".1f"),
        ("lag_ms", 9, ".1f"),
    )
    for name, entry in summary["joints"].items():
        cells = [
            f"{'-':>{width}}"
            if entry.get(key) is None
            else f"{entry[key]:>{width}{spec}}"
            for key, width, spec in columns
        ]
        print(f"  {name:<12}{''.join(cells)}")


def print_diagnostics(api) -> None:
    """Prints what the hand reports about itself, for a run that went wrong."""
    for label, reader in (
        ("Status", api.get_robot_status),
        ("Fault record", api.get_fault_report),
        ("Joint errors", api.get_error_report),
        ("Motor diagnostics", api.get_motor_diagnostics),
    ):
        try:
            print(f"  {label}: {reader()}")
        except (ModbusException, OSError) as error:
            print(f"  {label}: could not be read ({error})")


# ------------------------------------------------------------------------------
# --------------------------------- Main ---------------------------------------
# ------------------------------------------------------------------------------
def parse_args():
    """Parses and validates the command line."""
    parser = argparse.ArgumentParser(
        description="ARTUS Dex command-tracking test. ONLY for a hand that has "
        "been FULLY CALIBRATED and is in SLEEP MODE. The hand moves.",
    )
    parser.add_argument(
        "--motion-freq",
        type=float,
        nargs="+",
        default=[0.5],
        metavar="HZ",
        help="frequency of the joint motion, one full 0-90-0 swing per period "
        "(default 0.5); several values run in turn",
    )
    parser.add_argument(
        "--stream-freq",
        type=float,
        nargs="+",
        default=[100.0],
        metavar="HZ",
        help="frequency of the command stream on the bus (default 100); "
        "several values run in turn",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="seconds per run, rounded up to whole motion periods (default 10)",
    )
    parser.add_argument(
        "--fingers",
        nargs="+",
        choices=FINGERS,
        default=list(FINGERS),
        help="fingers to move (default: all four; the thumb is never moved)",
    )
    parser.add_argument("--min-angle", type=float, default=0.0, help="degrees")
    parser.add_argument("--max-angle", type=float, default=90.0, help="degrees")
    parser.add_argument(
        "--velocity",
        type=float,
        default=None,
        help="velocity limit sent to the moving joints, deg/s "
        "(default: each joint's maximum)",
    )
    parser.add_argument(
        "--effort",
        type=float,
        default=None,
        help="effort (torque) limit sent to every joint, Nm "
        "(default: each joint's maximum)",
    )
    parser.add_argument(
        "--wake-wait",
        type=float,
        default=5.0,
        metavar="S",
        help="seconds of silence on the bus after the start (wake-up) command, "
        "before anything else is sent (default 5)",
    )
    parser.add_argument(
        "--start-wait",
        type=float,
        default=5.0,
        metavar="S",
        help="seconds between sending the start pose and the first stream (default 5)",
    )
    parser.add_argument(
        "--readwrite",
        action="store_true",
        help="write targets and read positions in one FC 0x17 transaction "
        "(default: a write then a read); only for a hand known to answer FC 0x17",
    )
    parser.add_argument(
        "--position-only",
        action="store_true",
        help="no speed, effort or temperature reads",
    )
    parser.add_argument("--config", default=None, help="robot_config.yaml to use")
    parser.add_argument(
        "--output-dir", default="dex_tracking_logs", help="where sessions are written"
    )
    parser.add_argument(
        "--timing-log",
        action="store_true",
        help="also record the per-transaction timing debug log in the session",
    )
    parser.add_argument(
        "--yes", action="store_true", help="skip the confirmation prompt"
    )
    args = parser.parse_args()

    if min(args.motion_freq + args.stream_freq) <= 0 or args.duration <= 0:
        parser.error("frequencies and duration must be positive")
    if min(args.start_wait, args.wake_wait) < 0:
        parser.error("--start-wait and --wake-wait cannot be negative")
    if not 0 <= args.min_angle < args.max_angle <= 90:
        parser.error("need 0 <= --min-angle < --max-angle <= 90")
    args.fingers = [finger for finger in FINGERS if finger in args.fingers]
    return args


def main() -> int:
    """Runs every motion/stream frequency combination and saves the results."""
    args = parse_args()
    lo, hi = args.min_angle, args.max_angle

    print(PREREQUISITES.format(lo=lo, hi=hi))
    if not args.yes:
        answer = input("Is the hand fully calibrated and asleep? Type 'yes' to run: ")
        if answer.strip().lower() != "yes":
            print("Aborted.")
            return 1

    session_dir = os.path.join(args.output_dir, time.strftime("session-%Y%m%d-%H%M%S"))
    os.makedirs(session_dir)

    api = ArtusAPI(
        config_file=args.config,
        communication_frequency=args.stream_freq[0],
        timing_log=session_dir if args.timing_log else None,
    )
    hand_asleep = True  # False once this script has woken the hand
    pose_sent = False  # True once the thumb's hold angles are in the targets
    interrupted = False
    try:
        if api.robot_type != "artus_dex":
            print(f"This test is for the ARTUS Dex; connected: {api.robot_type}.")
            return 1
        status = api.get_robot_status()
        if not status or status[0] != "ACTUATOR_SLEEP":
            print(
                f"\nThe hand is not in sleep mode (status: {status}). Put it to sleep "
                "and run again. Nothing was sent to it."
            )
            return 1

        robot = api._robot_handler.robot
        d3_joints = [f"{finger}_flex" for finger in args.fingers]
        d2_joints = [f"{finger}_d2" for finger in args.fingers]
        moving = d3_joints + d2_joints
        velocity = {
            name: args.velocity or robot.hand_joints[name].max_velocity
            for name in moving
        }
        peak_speed = math.pi * max(args.motion_freq) * (hi - lo)
        if peak_speed > min(velocity.values()):
            print(
                f"WARNING: the fastest motion peaks at {peak_speed:.0f} deg/s, above "
                f"the velocity limit of {min(velocity.values()):g} deg/s: the joints "
                "cannot follow it fully."
            )

        hand_asleep = False
        # Start the hand the way artusutil does: send the start command and
        # leave the bus quiet while the hand brings its motors up. Polling the
        # status during the start-up, then commanding the instant it reported
        # ready, left the finger motors without torque on some runs.
        api.wake_up(control_type=3, wait=True)
        print(
            f"Start command sent; leaving the hand alone for {args.wake_wait:g} s ..."
        )
        time.sleep(args.wake_wait)
        deadline = time.monotonic() + ACTIVE_TIMEOUT_S
        status = api.get_robot_status()
        while (not status or status[0] != "ACTUATOR_ACTIVE") and (
            time.monotonic() < deadline
        ):
            time.sleep(0.2)
            status = api.get_robot_status()
        if not status or status[0] != "ACTUATOR_ACTIVE":
            print(f"\nThe hand did not reach ACTUATOR_ACTIVE (status: {status}).")
            print_diagnostics(api)
            return 1

        # The thumb must not move, and every position write carries all 18
        # joints: hold the thumb joints at the angles they are at now.
        measured = api.get_joint_angles()
        if not measured:
            print("\nCould not read the joint angles; not moving the hand.")
            return 1
        static = {name: 0 for name in robot.joint_names if name not in moving}
        static.update(
            {name: measured[name] for name in static if name.startswith("thumb_")}
        )
        print(
            "Thumb held at: "
            + ", ".join(f"{n} {a}" for n, a in static.items() if n.startswith("thumb_"))
        )

        # Start pose: d3 at lo, d2 at hi, thumb where it is, everything else at 0.
        d3_start, d2_start = motion_profile(0.0, 1.0, lo, hi)
        start_pose = {}
        for name, joint in robot.hand_joints.items():
            moving_start = d3_start if name in d3_joints else d2_start
            angle = static.get(name, moving_start)
            start_pose[name] = {
                "target_angle": angle,
                "target_velocity": SETUP_VELOCITY,
                "target_force": args.effort or joint.max_force,
            }
        pose_sent = True
        api.set_joint_targets(start_pose)
        print(f"Start pose sent; waiting {args.start_wait:g} s before streaming ...")
        time.sleep(args.start_wait)
        api.set_joint_targets(
            {name: {"target_velocity": velocity[name]} for name in moving}
        )

        # Refuse to stream at a hand that did not take the start pose.
        reached = api.get_joint_angles() or {}
        off = {
            name: (start_pose[name]["target_angle"], reached.get(name))
            for name in moving
            if reached.get(name) is None
            or abs(reached[name] - start_pose[name]["target_angle"])
            > START_POSE_TOLERANCE
        }
        if off:
            print(
                "\nThe hand did not move to the start pose, so it is not following "
                f"commands. Joint: (commanded, measured) = {off}"
            )
            print_diagnostics(api)
            return 1

        units = {"speed": robot.speed_unit, "effort": robot.effort_unit}
        # The API logs every feedback read at INFO; keep that out of the stream.
        log_level = api.logger.level
        for motion_hz in args.motion_freq:
            for stream_hz in args.stream_freq:
                print(
                    f"\nRunning motion {motion_hz:g} Hz at stream {stream_hz:g} Hz ..."
                )
                api.logger.setLevel(logging.WARNING)
                try:
                    run = run_stream(
                        api, d3_joints, d2_joints, motion_hz, stream_hz, args
                    )
                finally:
                    api.logger.setLevel(log_level)

                stem = os.path.join(
                    session_dir, f"motion_{motion_hz:g}Hz_stream_{stream_hz:g}Hz"
                )
                write_csv(
                    stem + ".csv", run, robot.joint_names, d3_joints, d2_joints, static
                )
                summary = summarise(run, d3_joints, d2_joints, units)
                if not run["interrupted"]:
                    summary["status_after"] = api.get_robot_status()
                    summary["fault_after"] = api.get_fault_report()
                summary["arguments"] = vars(args)
                with open(stem + ".json", "w") as file:
                    json.dump(summary, file, indent=2)
                print_summary(summary)
                gains = [entry.get("gain") for entry in summary["joints"].values()]
                if gains and all(gain is not None and gain < 0.3 for gain in gains):
                    print(
                        "\nWARNING: THE HAND DID NOT FOLLOW THIS RUN (every joint's "
                        "gain is below 0.3). What it reports:"
                    )
                    print_diagnostics(api)

                if run["interrupted"]:
                    interrupted = True
                    print("\nInterrupted: the hand was put to sleep.")
                    return 130
                time.sleep(PAUSE_BETWEEN_RUNS_S)
        return 0
    except KeyboardInterrupt:
        interrupted = True  # the API's SIGINT handler slept and disconnected
        print("\nInterrupted: the hand was put to sleep.")
        return 130
    finally:
        print(f"\nSession directory: {os.path.abspath(session_dir)}")
        if not interrupted:
            try:
                if pose_sent:
                    # fingers back to open at the setup speed; the thumb keeps
                    # its hold angle
                    robot = api._robot_handler.robot
                    api.set_joint_targets(
                        {
                            name: {"target_angle": 0, "target_velocity": SETUP_VELOCITY}
                            for name in robot.joint_names
                            if not name.startswith("thumb_")
                        }
                    )
                    time.sleep(SETUP_SETTLE_S)
                if not hand_asleep:
                    api.sleep()
            finally:
                api.disconnect()


if __name__ == "__main__":
    sys.exit(main())
