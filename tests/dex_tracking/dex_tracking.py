"""
Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023–2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

"""ARTUS Dex command-tracking and joint-friction test.

Measures how well the hand follows a stream of position targets at a chosen
streaming (communication) frequency and a chosen motion frequency. With
--ramp-velocity it instead moves the joints at constant speeds and fits the
joint friction (viscous B and Coulomb Fc) from the effort they need.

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

Ramp runs (--ramp-velocity V [V ...]): the same joints, the same mirror image,
but the target steps between --min-angle and --max-angle and the joints'
velocity limit is set to V, so the firmware drives every stroke at V deg/s and
rests RAMP_DWELL_S at each end. Mid-stroke (--fit-margin degrees away from
either end) each run gives the mean speed and effort of the up and the down
stroke. Both strokes cross the same angles, so half their difference holds only
the losses, tau = Fc + B * w; gravity and spring loads are the same both ways
and fall into the offset. After the last run a line through every velocity
gives B and Fc per joint (friction.json).

Hold runs (--hold [SECONDS] --friction FRICTION_JSON): the hand stays in
position control at --hold-angle with the fingers' torque limit at --effort
(0.35 Nm) while you push on the fingers. Next to the effort, the run's CSV
logs the friction loss at the measured speed and the external effort, effort
minus that loss (see external_effort).

Every transaction takes one send slot of the API's rate limiter, so the script
sets the bus rate to --stream-freq times the transactions per cycle (1 to 3)
and the cycle repeats at --stream-freq.

Each cycle of the stream, at --stream-freq:
    1. the position targets are written (FC 0x10) and the joint positions
       read back (FC 0x03). With --readwrite both go in one FC 0x17
       transaction instead; use it only on a hand known to answer FC 0x17;
    2. one more read fetches speed or effort in turn, and temperature once a
       second (leave this out with --position-only).

Several values of --motion-freq (or --ramp-velocity) and --stream-freq run
every combination in turn. Each run writes one CSV (a row per cycle) and one
JSON summary into a new session directory under --output-dir.

The data log (artusapi.data_log) is on as well and writes data.csv into a
data-log directory inside the session: every target and feedback value,
one column per joint and quantity, the same layout on every ARTUS robot.
Each run is marked in its event column, and the run's JSON summary names
the rows it covers. --no-data-log leaves it out.

Examples:
    python3 dex_tracking.py --motion-freq 0.5 --stream-freq 100
    python3 dex_tracking.py --motion-freq 0.25 0.5 1 2 --stream-freq 50 100 250
    python3 dex_tracking.py --motion-freq 1 --stream-freq 500 --position-only
    python3 dex_tracking.py --fingers index --max-angle 60 --duration 20
    python3 dex_tracking.py --ramp-velocity 25 50 100 200 400   # friction fit
    python3 dex_tracking.py --hold --friction <session>/friction.json   # push test

Ctrl+C ends the run, sends the fingers home at SETUP_VELOCITY and puts the
hand to sleep; the rows recorded so far are saved. A second Ctrl+C puts the
hand to sleep at once, where it is.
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
import signal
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
DEFAULT_MOTION_HZ = 0.5
SETUP_VELOCITY = 150  # deg/s, for the moves to the start pose and back to open
SETUP_SETTLE_S = 2.0  # seconds allowed for the move back to open at the end
PAUSE_BETWEEN_RUNS_S = 1.0
TEMPERATURE_PERIOD_S = 1.0  # temperature is read this often during a stream
MAX_CONSECUTIVE_FAILURES = 3
ACTIVE_TIMEOUT_S = 10.0  # the firmware takes targets only in ACTUATOR_ACTIVE
START_POSE_TOLERANCE = 10  # degrees; further off and the hand is not following
SINE_ANGLES = (0.0, 90.0)  # default --min-angle / --max-angle of a sine run
# Ramp runs: constant-speed strokes, each ended by the joints' arrival
RAMP_ANGLES = (10.0, 80.0)  # default ends: short of the end stops at 0 and 90
RAMP_CYCLES = 3  # default up-and-down strokes per ramp run
RAMP_DWELL_S = 0.5  # rest after the joints arrive, before the next stroke
ARRIVE_TOLERANCE_DEG = 3  # a joint this close to its target has arrived
STROKE_TIMEOUT_FACTOR = 2.0  # a stroke ends anyway after this times its travel
STROKE_TIMEOUT_EXTRA_S = 1.0  # ... plus this and the dwell
RAMP_MAX_OVERSHOOT_DEG = 5  # further past the target aborts the run and the sweep
FIT_MARGIN_DEG = 10.0  # default: friction samples stay this far from either end
# Hold runs: the hand holds a pose in position control while you push on it
HOLD_S = 15.0  # default length of a hold run
HOLD_ANGLE_DEG = 45.0  # default d3 angle held (d2 at its mirror image)
HOLD_EFFORT_NM = 0.35  # default torque limit of the held finger joints
HOLD_VELOCITY = SETUP_VELOCITY  # a pushed joint returns to its target this fast
# Fc * sign(w) is taken as Fc * tanh(w / this), deg/s: continuous at rest, where
# the speed reads a few deg/s of noise
FRICTION_SIGN_SMOOTHING = 5.0

# feedback field -> the ArtusAPI getter that reads it
AUX_READERS = {
    "speed": "get_joint_speeds",
    "effort": "get_joint_effort",
    "temperature": "get_joint_temperatures",
}

PREREQUISITES = """
========================================================================
  ARTUS Dex command-tracking test

  ONLY RUN THIS ON A HAND THAT
    1. HAS BEEN FULLY CALIBRATED, and
    2. IS IN SLEEP MODE right now.

  THE HAND WILL MOVE: {motion}
========================================================================
"""


# ------------------------------------------------------------------------------
# ----------------------------- Limits, Ctrl+C ---------------------------------
# ------------------------------------------------------------------------------
def finger_limits(fingers, value) -> dict:
    """Velocity or effort limits that apply to each finger's flex and d2 as given.

    In position control the Dex firmware turns joint velocity and effort into
    motor speed and current caps, and the d3 differential mixes flex and
    spread: the flex motors get rf * (v_flex +/- v_spread) and
    tau_flex / (2rf + re) +/- tau_spread / 2rf, then every motor of the group
    the largest of them (d3.c; dex_diff_equalize_velocity and
    dex_diff_equalize_current in dex.c). A spread limit would raise the flex
    limit: a spread velocity of 150 turns a 50 deg/s flex cap into about 200,
    a spread effort of 0.35 Nm lets the flex push well past 0.35 Nm. With the
    spread at 0 the flex gets exactly its own limit, and the spread can still
    move: it shares the same motor caps.

    Args:
        fingers: Finger names.
        value: The limit (deg/s or Nm), one number for every joint or a dict
            by joint name.

    Returns:
        {joint: value} for <finger>_flex, <finger>_d2 and <finger>_spread.
    """
    limits = {}
    for finger in fingers:
        for joint in (f"{finger}_flex", f"{finger}_d2"):
            limits[joint] = value[joint] if isinstance(value, dict) else value
        limits[f"{finger}_spread"] = 0
    return limits


def send_limits(api, field, limits) -> None:
    """Sends {joint: value} as `field` ('target_velocity' or 'target_effort').

    Send limits on their own, before a position: set_joint_targets writes the
    position field first, so in one call the move would start under the old
    limits.
    """
    api.set_joint_targets({name: {field: value} for name, value in limits.items()})


class StopRequest:
    """Turns the first Ctrl+C into a request to stop cleanly.

    ArtusAPI's own SIGINT handler puts the hand to sleep and disconnects at
    once, wherever the fingers are. While this is installed, the first Ctrl+C
    only sets `requested`: the running stroke is ended, the fingers go home
    at SETUP_VELOCITY, then the hand sleeps. It also hands SIGINT back to the
    handler it replaced, so a second Ctrl+C still sleeps the hand at once.
    Install it after ArtusAPI is constructed; ArtusAPI.disconnect() puts the
    original handler back.
    """

    def __init__(self):
        self.requested = False
        self._previous = signal.getsignal(signal.SIGINT)
        signal.signal(signal.SIGINT, self._handle)

    def _handle(self, signum, frame) -> None:
        self.requested = True
        signal.signal(signal.SIGINT, self._previous)
        print(
            "\nCtrl+C: stopping. The fingers go home, then the hand sleeps. "
            "Ctrl+C again to put it to sleep where it is."
        )

    def sleep(self, seconds: float) -> bool:
        """Sleeps up to `seconds`, less if a stop is requested.

        Returns:
            True if a stop has been requested.
        """
        deadline = time.monotonic() + seconds
        while not self.requested and time.monotonic() < deadline:
            time.sleep(min(0.1, max(0.0, deadline - time.monotonic())))
        return self.requested


# ------------------------------------------------------------------------------
# -------------------------------- Motion --------------------------------------
# ------------------------------------------------------------------------------
class Motion:
    """Targets of one run: d3 swings between lo and hi, d2 is its mirror image.

    Every run starts and ends at the start pose, d3 at lo and d2 at hi.
    run_stream calls reset() once, then targets() every cycle with the
    positions read in the cycle before; once `done` is set, targets() returns
    the start pose. Subclasses give the shape of d3 and decide when the run
    is over.

    Attributes:
        lo, hi: Ends of the swing, in degrees.
        name: Stem of the run's file names.
        periods: Up-and-down periods in the run.
        velocity: Velocity limit for the moving joints during the run, deg/s,
            or None to keep the session's (--velocity or each joint's maximum).
        peak_speed: Fastest joint speed the motion asks for, deg/s.
        done: True once the run is over.
        exit_velocity: Velocity limit to send before the start pose at the
            end, or None to keep the run's.
        stopped: True if the run was ended early (stop()).
    """

    def __init__(self, lo: float, hi: float):
        self.lo, self.hi = lo, hi
        self.reset()

    def reset(self) -> None:
        """Prepares a new run of this motion."""
        self.done = False
        self.exit_velocity = None
        self.stopped = False

    def stop(self) -> None:
        """Ends the run now: the joints go back to the start pose at
        SETUP_VELOCITY, not at the run's velocity limit."""
        self.done = self.stopped = True
        self.exit_velocity = SETUP_VELOCITY

    def mirror(self, d3: float) -> int:
        """d2 for a d3 angle: d3 + d2 == lo + hi."""
        return round(self.lo + self.hi) - round(d3)

    def start_pose(self) -> tuple:
        """Returns (d3, d2) of the start pose."""
        return round(self.lo), self.mirror(self.lo)

    def targets(self, t: float, angles) -> tuple:
        """Returns (d3, d2) for t seconds into the run, whole degrees
        (positions are int8 on the bus).

        Args:
            t: Seconds since the start of the run.
            angles: Joint positions read in the previous cycle, or None.
        """
        if not self.done:
            d3 = self._d3_target(t, angles)
        if self.done:
            return self.start_pose()
        return round(d3), self.mirror(d3)

    def _d3_target(self, t: float, angles) -> float:
        """d3 angle at t; sets `done` when the run is over."""
        raise NotImplementedError

    def describe(self) -> dict:
        """What goes into the run's JSON summary."""
        raise NotImplementedError


class SineMotion(Motion):
    """d3 is a raised cosine: from lo up to hi and back once per period.

    The streamed targets shape the motion; the velocity limit stays at the
    session's. The run lasts whole periods.
    """

    def __init__(self, lo: float, hi: float, motion_hz: float, duration_s: float):
        super().__init__(lo, hi)
        self.motion_hz = motion_hz
        self.name = f"motion_{motion_hz:g}Hz"
        self.period_s = 1 / motion_hz
        self.periods = max(1, math.ceil(duration_s * motion_hz - 1e-9))
        self.velocity = None
        self.peak_speed = math.pi * motion_hz * (hi - lo)

    def _d3_target(self, t: float, angles) -> float:
        self.done = t >= self.periods * self.period_s
        return self.lo + (self.hi - self.lo) * 0.5 * (
            1 - math.cos(2 * math.pi * self.motion_hz * t)
        )

    def describe(self) -> dict:
        return {"profile": "sine", "motion_hz": self.motion_hz}


class RampMotion(Motion):
    """Constant-speed strokes between lo and hi, ended by the joints' arrival.

    The target jumps to the far end and the joints' velocity limit, set to
    `velocity`, makes the firmware drive the stroke at that speed. The stroke
    is over once every moving joint has read within ARRIVE_TOLERANCE_DEG of
    its target for RAMP_DWELL_S; only then does the target jump back. A
    stroke that has not arrived after STROKE_TIMEOUT_FACTOR times its
    expected travel time plus STROKE_TIMEOUT_EXTRA_S is ended anyway and
    counted in `stroke_timeouts`.

    The firmware only caps the speed; it plans no deceleration, so at a high
    velocity a joint can run past its target, toward the end stop. Every
    cycle checks how far each joint has gone past its current target; beyond
    RAMP_MAX_OVERSHOOT_DEG the run is aborted (`aborted` holds the reason)
    and the joints are sent back to the start pose at SETUP_VELOCITY.
    """

    def __init__(self, lo, hi, velocity, cycles, d3_joints, d2_joints):
        self.name = f"ramp_{velocity:g}dps"
        self.velocity = velocity
        self.peak_speed = velocity
        self.periods = cycles
        self.d3_joints, self.d2_joints = list(d3_joints), list(d2_joints)
        self.timeout_s = (
            STROKE_TIMEOUT_FACTOR * (hi - lo) / velocity
            + STROKE_TIMEOUT_EXTRA_S
            + RAMP_DWELL_S
        )
        super().__init__(lo, hi)

    def reset(self) -> None:
        super().reset()
        self.stroke = 0  # even strokes go up (d3 to hi), odd ones down
        self.stroke_start_s = None
        self.arrived_s = None
        self.stroke_timeouts = 0
        self.aborted = None
        self.overshoot = {name: 0.0 for name in self.d3_joints + self.d2_joints}

    def _goal(self, name: str) -> float:
        """Target of one joint in the current stroke."""
        d3 = self.hi if self.stroke % 2 == 0 else self.lo
        return d3 if name in self.d3_joints else self.mirror(d3)

    def _d3_target(self, t: float, angles) -> float:
        if self.stroke_start_s is None:
            self.stroke_start_s = t
        if angles:
            self._check(t, angles)
        if self.arrived_s is not None and t - self.arrived_s >= RAMP_DWELL_S:
            self._next_stroke(t)
        elif t - self.stroke_start_s >= self.timeout_s:
            self.stroke_timeouts += 1
            self._next_stroke(t)
        return self.hi if self.stroke % 2 == 0 else self.lo

    def _check(self, t: float, angles) -> None:
        """Overshoot and arrival of the current stroke, from fresh positions."""
        arrived = True
        for name in self.overshoot:
            goal = self._goal(name)
            # a joint heading for the upper end overshoots above its goal
            heading_up = goal > (self.lo + self.hi) / 2
            past = angles[name] - goal if heading_up else goal - angles[name]
            self.overshoot[name] = max(self.overshoot[name], past)
            if past > RAMP_MAX_OVERSHOOT_DEG:
                self.aborted = (
                    f"{name} ran {past:g} deg past its target {goal:g} at "
                    f"{self.velocity:g} deg/s (limit {RAMP_MAX_OVERSHOOT_DEG:g})"
                )
                self.stop()
            arrived &= abs(angles[name] - goal) <= ARRIVE_TOLERANCE_DEG
        if arrived and self.arrived_s is None:
            self.arrived_s = t

    def _next_stroke(self, t: float) -> None:
        self.stroke += 1
        self.stroke_start_s, self.arrived_s = t, None
        self.done = self.done or self.stroke >= 2 * self.periods

    def describe(self) -> dict:
        return {
            "profile": "ramp",
            "ramp_velocity": self.velocity,
            "dwell_s": RAMP_DWELL_S,
            "stroke_timeout_s": self.timeout_s,
            "strokes": self.stroke,
            "stroke_timeouts": self.stroke_timeouts,
            "aborted": self.aborted,
        }


class HoldMotion(Motion):
    """Holds d3 at `angle` and d2 at its mirror image for `duration_s`.

    The hand stays in position control with the run's torque limit, so a
    joint pushed by hand gives way once the push beats the limit and comes
    back at HOLD_VELOCITY when released.
    """

    def __init__(self, lo: float, hi: float, angle: float, duration_s: float):
        super().__init__(lo, hi)
        self.angle = angle
        self.duration_s = duration_s
        self.name = f"hold_{duration_s:g}s"
        self.periods = 1
        self.velocity = HOLD_VELOCITY
        self.peak_speed = 0.0

    def start_pose(self) -> tuple:
        return round(self.angle), self.mirror(self.angle)

    def _d3_target(self, t: float, angles) -> float:
        self.done = t >= self.duration_s
        return self.angle

    def describe(self) -> dict:
        return {"profile": "hold", "hold_angle": self.angle, "hold_s": self.duration_s}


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
def run_stream(api, d3_joints, d2_joints, motion, stream_hz, args, stop) -> dict:
    """Streams one motion at one stream frequency and records it.

    Args:
        api: Connected, awake ArtusAPI at the start pose, with the run's
            velocity limit already sent.
        d3_joints: Names of the d3 (flex) joints to move.
        d2_joints: Names of the d2 joints to move.
        motion: The run's Motion. Each cycle's targets come from it, given the
            positions read in the cycle before; the run ends when it is done.
        stream_hz: Frequency of the command stream.
        args: Parsed command-line arguments.
        stop: StopRequest; once requested the motion is stopped and the
            joints sent to the start pose.

    Returns:
        Dict with the recorded 'rows', the run timing, 'total_s' (when the
        motion ended), 'stopped' and 'interrupted'.
    """
    motion.reset()
    total_s = None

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
    angles = None  # positions read in the previous cycle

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
            if stop.requested and not motion.done:
                motion.stop()
            d3, d2 = motion.targets(t_cmd, angles)  # the start pose once done
            finished = motion.done
            if finished:
                total_s = t_cmd
            for name in d3_joints:
                targets[name]["target_angle"] = d3
            for name in d2_joints:
                targets[name]["target_angle"] = d2

            angles = aux_name = aux = t_aux = None
            try:
                if finished and motion.exit_velocity is not None:
                    send_limits(
                        api,
                        "target_velocity",
                        finger_limits(args.fingers, motion.exit_velocity),
                    )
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
        **motion.describe(),
        "stream_hz": stream_hz,
        "bus_hz": stream_hz * slots_per_cycle,
        "transaction": "readwrite (FC 0x17)"
        if args.readwrite
        else "write (FC 0x10) then read (FC 0x03)",
        "periods": motion.periods,
        "total_s": total_s if total_s is not None else (rows[-1][1] if rows else 0.0),
        "achieved_hz": (len(rows) - 1) / elapsed_s if len(rows) > 1 else 0.0,
        "stopped": motion.stopped,
        "overruns": limiter.overruns,
        "failures": failures,
        "interrupted": interrupted,
    }


# ------------------------------------------------------------------------------
# ------------------------------ Output ----------------------------------------
# ------------------------------------------------------------------------------
def write_csv(
    path, run, joint_names, d3_joints, d2_joints, static, external=None
) -> None:
    """Writes one row per stream cycle.

    Columns: cycle, t_cmd_s (send slot the target was computed for), t_rx_s
    (position reply received), t_aux_s (second read received), then for every
    joint <joint>_target / _position / _speed / _effort / _temperature, and
    for every joint in `external` also _friction and _external. Speed,
    effort, temperature, friction and external are filled only in the cycles
    that read them.

    Args:
        path: CSV file to write.
        run: Result of run_stream.
        joint_names: All joint names of the hand, in bus order.
        d3_joints: Names of the moving d3 joints.
        d2_joints: Names of the moving d2 joints.
        static: Held target angle of every joint that does not move.
        external: {joint: external_effort output}, or None.
    """
    external = external or {}
    fields = ("target", "position", "speed", "effort", "temperature")
    estimates = ("friction", "external")
    header = ["cycle", "t_cmd_s", "t_rx_s", "t_aux_s"]
    for name in joint_names:
        header += [f"{name}_{field}" for field in fields]
        if name in external:
            header += [f"{name}_{field}" for field in estimates]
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
                if name in external:
                    pair = external[name].get(cycle)
                    row += ["", ""] if pair is None else [f"{v:.4f}" for v in pair]
            writer.writerow(row)


def tracking_figures(rows, motion, name, column) -> dict:
    """Tracking figures of one joint in a sine run.

    RMS and peak error between the target and the position read in the same
    cycle, and the gain and lag of the position against the target at the
    motion frequency (a sine fit; the first motion period is left out when
    there is more than one). The lag includes the bus round trip and the
    hand's 4 ms feedback refresh.

    Args:
        rows: The run's rows that have positions, before the run ended.
        motion: The run's SineMotion.
        name: Joint name.
        column: Index of the joint's target in a row (3 for d3, 4 for d2).
    """
    entry = {}
    if rows:
        errors = [r[5][name] - r[column] for r in rows]
        entry["rms_error_deg"] = math.sqrt(sum(e * e for e in errors) / len(errors))
        entry["max_error_deg"] = max(abs(e) for e in errors)
    skip_s = motion.period_s if motion.periods > 1 else 0.0
    fit_rows = [r for r in rows if r[1] >= skip_s]
    if len(fit_rows) >= 8:
        cmd_r, cmd_phase = fit_sine(
            [r[1] for r in fit_rows], [r[column] for r in fit_rows], motion.motion_hz
        )
        fb_r, fb_phase = fit_sine(
            [r[2] for r in fit_rows], [r[5][name] for r in fit_rows], motion.motion_hz
        )
        lag = (fb_phase - cmd_phase + math.pi) % (2 * math.pi) - math.pi
        entry["gain"] = fb_r / cmd_r if cmd_r else None
        entry["lag_deg"] = math.degrees(lag)
        entry["lag_ms"] = lag / (2 * math.pi * motion.motion_hz) * 1000
    return entry


def stroke_figures(rows, motion, name, column, margin) -> dict:
    """Mid-stroke speed and effort of one joint in a ramp run, per direction.

    A sample counts when the position read in its cycle is more than
    `margin` degrees from either end; its direction ('up' toward hi, 'down'
    toward lo) is the side the joint's target is on. That leaves out the
    rests, the reversals and the end stops.

    Args:
        rows: The run's rows that have positions, before the run ended.
        motion: The run's RampMotion.
        name: Joint name.
        column: Index of the joint's target in a row (3 for d3, 4 for d2).
        margin: Degrees kept clear of each end.

    Returns:
        <dir>_speed / <dir>_effort (means), <dir>_speed_sd / <dir>_effort_sd
        and <dir>_samples (effort samples) for dir in up, down; None where a
        direction has no samples. 'overshoot_deg': furthest the joint went
        past its target (negative: it never reached it).
    """
    lo, hi = motion.lo, motion.hi
    middle = (lo + hi) / 2
    samples = {d: {"speed": [], "effort": []} for d in ("up", "down")}
    for r in rows:
        position, direction = r[5][name], "up" if r[column] > middle else "down"
        if not (lo + margin < position < hi - margin) or not r[8]:
            continue
        if r[6] in samples[direction]:
            samples[direction][r[6]].append(r[8][name])

    entry = {}
    for direction, fields in samples.items():
        for field, values in fields.items():
            n = len(values)
            mean = sum(values) / n if n else None
            entry[f"{direction}_{field}"] = mean
            entry[f"{direction}_{field}_sd"] = (
                math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1))
                if n > 1
                else None
            )
        entry[f"{direction}_samples"] = len(fields["effort"])
    entry["overshoot_deg"] = motion.overshoot[name]
    return entry


def hold_figures(rows, name, column, external) -> dict:
    """How far one joint was pushed in a hold run, and the efforts it saw.

    Args:
        rows: The run's rows that have positions, before the run ended.
        name: Joint name.
        column: Index of the joint's target in a row (3 for d3, 4 for d2).
        external: external_effort output for the joint, or None.

    Returns:
        'max_push_deg' (largest |position - target|), 'effort_min' /
        'effort_max', and 'external_min' / 'external_max' when `external`
        is given.
    """
    entry = {}
    if rows:
        entry["max_push_deg"] = max(abs(r[5][name] - r[column]) for r in rows)
    efforts = [r[8][name] for r in rows if r[8] and r[6] == "effort"]
    if efforts:
        entry["effort_min"], entry["effort_max"] = min(efforts), max(efforts)
    cycles = {r[0] for r in rows}
    values = [
        ext for cycle, (_loss, ext) in (external or {}).items() if cycle in cycles
    ]
    if values:
        entry["external_min"], entry["external_max"] = min(values), max(values)
    return entry


def summarise(run, motion, d3_joints, d2_joints, units, margin, external=None) -> dict:
    """Computes the figures of one run: tracking for a sine run, mid-stroke
    speed and effort for a ramp run, push and efforts for a hold run (see
    tracking_figures, stroke_figures, hold_figures).

    Args:
        run: Result of run_stream.
        motion: The run's Motion.
        d3_joints: Names of the moving d3 joints.
        d2_joints: Names of the moving d2 joints.
        units: Dict with the 'speed' and 'effort' unit strings.
        margin: Degrees kept clear of each end in a ramp run.
        external: Hold runs: {joint: external_effort output}, or None.

    Returns:
        JSON-serialisable summary.
    """
    rows = [r for r in run["rows"] if r[5] is not None and r[1] < run["total_s"]]
    joints = {}
    for name in d3_joints + d2_joints:
        column = 3 if name in d3_joints else 4
        if isinstance(motion, RampMotion):
            entry = stroke_figures(rows, motion, name, column, margin)
        elif isinstance(motion, HoldMotion):
            entry = hold_figures(rows, name, column, (external or {}).get(name))
        else:
            entry = tracking_figures(rows, motion, name, column)
        for field in AUX_READERS:
            values = [abs(r[8][name]) for r in run["rows"] if r[8] and r[6] == field]
            if values:
                entry[f"max_abs_{field}"] = max(values)
        joints[name] = entry
    summary = {key: value for key, value in run.items() if key != "rows"}
    summary.update(cycles=len(run["rows"]), units=units, joints=joints)
    return summary


def print_table(rows, columns, header_lines) -> None:
    """Prints one line per (name, entry); '-' where a value is missing.

    Args:
        rows: Iterable of (name, dict) pairs.
        columns: (key, width, format spec) per column.
        header_lines: Header lines, printed as given.
    """
    for line in header_lines:
        print(line)
    for name, entry in rows:
        cells = [
            f"{'-':>{width}}"
            if entry.get(key) is None
            else f"{entry[key]:>{width}{spec}}"
            for key, width, spec in columns
        ]
        print(f"  {name:<12}{''.join(cells)}")


def print_summary(summary) -> None:
    """Prints the summary of one run as a small table."""
    label = {
        "ramp": lambda: f"ramp {summary['ramp_velocity']:g} deg/s",
        "hold": lambda: (
            f"hold {summary['hold_s']:g} s at {summary['hold_angle']:g} deg"
        ),
        "sine": lambda: f"motion {summary['motion_hz']:g} Hz",
    }[summary["profile"]]()
    print(
        f"\n{label}, stream {summary['stream_hz']:g} Hz: "
        f"{summary['cycles']} cycles, achieved {summary['achieved_hz']:.1f} Hz, "
        f"{summary['overruns']} overruns, {summary['failures']} failed transactions"
        f"\n  per cycle: {summary['transaction']}"
    )
    joints = summary["joints"].items()
    if summary["profile"] == "hold":
        effort = summary["units"]["effort"]
        print_table(
            joints,
            (
                ("max_push_deg", 8, ".0f"),
                ("effort_min", 9, ".3f"),
                ("effort_max", 9, ".3f"),
                ("external_min", 9, ".3f"),
                ("external_max", 9, ".3f"),
            ),
            (
                f"  {'':<12}{'pushed':>8}{'effort':>18}{'external':>18}",
                f"  {'joint':<12}{'max':>8}{'min':>9}{'max':>9}{'min':>9}{'max':>9}",
                f"  {'':<12}{'[deg]':>8}{f'[{effort}]':>18}{f'[{effort}]':>18}",
            ),
        )
        return
    if summary["profile"] == "ramp":
        speed, effort = summary["units"]["speed"], summary["units"]["effort"]
        print_table(
            joints,
            (
                ("up_speed", 9, ".0f"),
                ("up_effort", 9, ".3f"),
                ("down_speed", 9, ".0f"),
                ("down_effort", 9, ".3f"),
                ("up_samples", 7, "d"),
                ("down_samples", 7, "d"),
                ("overshoot_deg", 10, ".0f"),
            ),
            (
                f"  mid-stroke means  {'up':>14}{'':>4}{'down':>14}{'samples':>13}",
                (
                    f"  {'joint':<12}{'speed':>9}{'effort':>9}{'speed':>9}"
                    f"{'effort':>9}{'up':>7}{'down':>7}{'overshoot':>10}"
                ),
                (
                    f"  {'':<12}{f'[{speed}]':>9}{f'[{effort}]':>9}"
                    f"{f'[{speed}]':>9}{f'[{effort}]':>9}{'':>14}{'[deg]':>10}"
                ),
            ),
        )
        print(f"  {summary['strokes']} strokes, {summary['stroke_timeouts']} timed out")
        if summary["stroke_timeouts"]:
            print(
                "  WARNING: some strokes ended before every joint arrived "
                f"(within {ARRIVE_TOLERANCE_DEG} deg); the joints may not reach "
                "this speed or these angles."
            )
        if summary["aborted"]:
            print(f"  ABORTED: {summary['aborted']}")
        return
    print_table(
        joints,
        (
            ("rms_error_deg", 9, ".2f"),
            ("max_error_deg", 9, ".0f"),
            ("gain", 7, ".2f"),
            ("lag_deg", 9, ".1f"),
            ("lag_ms", 9, ".1f"),
        ),
        (
            f"  {'joint':<12}{'rms err':>9}{'max err':>9}{'gain':>7}{'lag':>9}{'lag':>9}",
            f"  {'':<12}{'[deg]':>9}{'[deg]':>9}{'':>7}{'[deg]':>9}{'[ms]':>9}",
        ),
    )


# ------------------------------------------------------------------------------
# ------------------------------ Friction fit ----------------------------------
# ------------------------------------------------------------------------------
def friction_points(summaries, joint) -> list:
    """One (speed, loss, offset) point per ramp run of one joint.

    The up and down strokes cross the same angles, so anything that depends
    on the angle alone (gravity, springs) is the same both ways:
        effort_up   = offset + Fc + B * speed_up
        effort_down = offset - Fc - B * speed_down_magnitude
    Half the difference is the loss at the mean stroke speed, half the sum
    the offset.

    Args:
        summaries: Ramp run summaries (summarise output).
        joint: Joint name.

    Returns:
        List of dicts with 'ramp_velocity', 'speed', 'loss' and 'offset',
        for the runs where the joint has both directions.
    """
    points = []
    for summary in summaries:
        e = summary["joints"][joint]
        values = (e["up_speed"], e["down_speed"], e["up_effort"], e["down_effort"])
        if None in values:
            continue
        up_speed, down_speed, up_effort, down_effort = values
        points.append(
            {
                "ramp_velocity": summary["ramp_velocity"],
                "speed": (up_speed - down_speed) / 2,
                "loss": (up_effort - down_effort) / 2,
                "offset": (up_effort + down_effort) / 2,
            }
        )
    return points


def fit_friction(points) -> dict:
    """Least-squares line loss = Fc + B * speed through the points.

    Args:
        points: friction_points output.

    Returns:
        Dict with 'B' (effort per speed unit), 'Fc', 'offset' (mean), 'r2'
        and 'points'; B, Fc and r2 are None when fewer than two distinct
        speeds (r2 needs three points).
    """
    fit = {"B": None, "Fc": None, "r2": None, "points": points}
    n = len(points)
    fit["offset"] = sum(p["offset"] for p in points) / n if n else None
    if n < 2:
        return fit
    xs, ys = [p["speed"] for p in points], [p["loss"] for p in points]
    x_mean, y_mean = sum(xs) / n, sum(ys) / n
    sxx = sum((x - x_mean) ** 2 for x in xs)
    if sxx == 0:
        return fit
    slope = sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys)) / sxx
    fit["B"], fit["Fc"] = slope, y_mean - slope * x_mean
    ss_tot = sum((y - y_mean) ** 2 for y in ys)
    if n > 2 and ss_tot > 0:
        ss_res = sum((y - fit["Fc"] - slope * x) ** 2 for x, y in zip(xs, ys))
        fit["r2"] = 1 - ss_res / ss_tot
    return fit


def friction_units(units) -> dict:
    """Units of B, Fc and speed in a friction.json, from the robot's
    'speed' and 'effort' units. report_friction writes them and
    load_friction checks them."""
    return {
        "B": f"{units['effort']}/({units['speed']})",
        "Fc": units["effort"],
        "speed": units["speed"],
    }


def load_friction(path, units) -> dict:
    """Reads B and Fc per joint from a friction.json written by report_friction.

    Args:
        path: The friction.json file.
        units: Dict with the robot's 'speed' and 'effort' unit strings.

    Returns:
        {joint: {'B': ..., 'Fc': ...}} for the joints with both values.

    Raises:
        ValueError: If the file's units are not the robot's.
    """
    with open(path) as file:
        data = json.load(file)
    expected = friction_units(units)
    found = {key: data.get("units", {}).get(key) for key in expected}
    if found != expected:
        raise ValueError(f"{path}: units {found}, this robot needs {expected}")
    return {
        joint: {"B": fit["B"], "Fc": fit["Fc"]}
        for joint, fit in data["joints"].items()
        if fit.get("B") is not None and fit.get("Fc") is not None
    }


def friction_loss(friction, speed) -> float:
    """Effort lost to friction at `speed`: Fc * tanh(speed / smoothing) + B * speed.

    The tanh stands in for sign(speed) so that a joint at rest, whose speed
    reads a little noise, is not given +/-Fc at random. At rest the true
    friction is anywhere in [-Fc, Fc] and cannot be known from the speed.

    Args:
        friction: {'B': ..., 'Fc': ...} of one joint (load_friction).
        speed: Joint speed, in the unit the values were fitted in.
    """
    return friction["Fc"] * math.tanh(speed / FRICTION_SIGN_SMOOTHING) + (
        friction["B"] * speed
    )


def external_effort(rows, name, friction) -> dict:
    """Friction loss and external effort of one joint, per effort sample.

    Speed and effort are read in alternate cycles, so each effort sample is
    paired with the speed read before it (one cycle, or two around a
    temperature read).

    external = effort - friction_loss(speed): the effort the joint spends
    against everything outside its own friction, i.e. a push plus any
    gravity or spring load. It holds against the push, so a push reads with
    the opposite sign: pushing the finger toward smaller angles reads
    positive. While the joint is pushed back past its torque limit, external
    is the limit plus the friction the push also has to overcome.

    Args:
        rows: The run's rows (run_stream).
        name: Joint name.
        friction: {'B': ..., 'Fc': ...} of the joint.

    Returns:
        {cycle: (friction loss, external effort)} for every effort sample
        that has a speed before it.
    """
    out = {}
    speed = None
    for cycle, *_, aux_name, _t_aux, aux in rows:
        if not aux:
            continue
        if aux_name == "speed":
            speed = aux[name]
        elif aux_name == "effort" and speed is not None:
            loss = friction_loss(friction, speed)
            out[cycle] = (loss, aux[name] - loss)
    return out


def report_friction(summaries, joints, units, path) -> None:
    """Fits B and Fc per joint over the ramp runs, prints them and writes
    them to `path` as JSON.

    Args:
        summaries: Ramp run summaries, one per velocity.
        joints: Moving joint names.
        units: Dict with the 'speed' and 'effort' unit strings.
        path: JSON file to write.
    """
    if not summaries:
        return
    fits = {joint: fit_friction(friction_points(summaries, joint)) for joint in joints}
    speed, effort = units["speed"], units["effort"]
    per_rad = units["speed"] == "deg/s"  # the Dex reports joint speed in deg/s
    for fit in fits.values():
        fit["B_per_rad"] = (
            fit["B"] / math.radians(1) if per_rad and fit["B"] is not None else None
        )
    with open(path, "w") as file:
        json.dump(
            {
                "model": "loss = Fc * sign(speed) + B * speed, mid-stroke; "
                "offset = what the up and down strokes share (gravity, springs)",
                "units": {
                    **friction_units(units),
                    "B_per_rad": f"{effort}*s/rad" if per_rad else None,
                    "offset": effort,
                },
                "joints": fits,
            },
            file,
            indent=2,
        )
    print(
        f"\nJoint friction over {len(summaries)} ramp velocities (written to {path}):"
    )
    print_table(
        fits.items(),
        (
            ("B", 13, ".5f"),
            ("B_per_rad", 13, ".4f"),
            ("Fc", 9, ".3f"),
            ("offset", 9, ".3f"),
            ("r2", 6, ".2f"),
        ),
        (
            f"  {'joint':<12}{'B':>13}{'B':>13}{'Fc':>9}{'offset':>9}{'R2':>6}",
            (
                f"  {'':<12}{f'[{effort}/({speed})]':>13}{f'[{effort}*s/rad]':>13}"
                f"{f'[{effort}]':>9}{f'[{effort}]':>9}"
            ),
        ),
    )
    if len(summaries) < 2:
        print("  B and Fc need at least two --ramp-velocity values.")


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
        default=None,
        metavar="HZ",
        help="frequency of the sine motion, one full 0-90-0 swing per period "
        f"(default {DEFAULT_MOTION_HZ:g}); several values run in turn",
    )
    parser.add_argument(
        "--ramp-velocity",
        type=float,
        nargs="+",
        default=None,
        metavar="DEG_S",
        help="instead of the sine: constant-speed strokes between the angles, "
        "the joints' velocity limit set to each value in turn (deg/s); after "
        "the last run B and Fc are fitted per joint. Give several velocities",
    )
    parser.add_argument(
        "--ramp-cycles",
        type=int,
        default=RAMP_CYCLES,
        help=f"up-and-down strokes per ramp run (default {RAMP_CYCLES})",
    )
    parser.add_argument(
        "--hold",
        type=float,
        nargs="?",
        const=HOLD_S,
        default=None,
        metavar="SECONDS",
        help="instead of moving: hold the fingers in position control for this "
        f"long (default {HOLD_S:g} s) while you push on them; logs the effort and "
        "the external effort (effort minus the --friction losses)",
    )
    parser.add_argument(
        "--hold-angle",
        type=float,
        default=HOLD_ANGLE_DEG,
        metavar="DEG",
        help=f"hold runs: d3 angle held, d2 at its mirror image (default {HOLD_ANGLE_DEG:g})",
    )
    parser.add_argument(
        "--friction",
        default=None,
        metavar="FRICTION_JSON",
        help="hold runs (required): friction.json of a ramp session, the B and Fc "
        "taken out of the effort",
    )
    parser.add_argument(
        "--fit-margin",
        type=float,
        default=FIT_MARGIN_DEG,
        metavar="DEG",
        help="ramp runs: friction samples stay this many degrees away from either "
        f"end, clear of the reversals and the end stops (default {FIT_MARGIN_DEG:g})",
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
        help="seconds per sine run, rounded up to whole motion periods (default 10)",
    )
    parser.add_argument(
        "--fingers",
        nargs="+",
        choices=FINGERS,
        default=list(FINGERS),
        help="fingers to move (default: all four; the thumb is never moved)",
    )
    parser.add_argument(
        "--min-angle",
        type=float,
        default=None,
        help=f"lower end of the swing, degrees (default {SINE_ANGLES[0]:g}; "
        f"ramp runs {RAMP_ANGLES[0]:g})",
    )
    parser.add_argument(
        "--max-angle",
        type=float,
        default=None,
        help=f"upper end of the swing, degrees (default {SINE_ANGLES[1]:g}; "
        f"ramp runs {RAMP_ANGLES[1]:g}, short of the end stop)",
    )
    parser.add_argument(
        "--velocity",
        type=float,
        default=None,
        help="sine runs: velocity limit sent to the moving joints, deg/s "
        "(default: each joint's maximum)",
    )
    parser.add_argument(
        "--effort",
        type=float,
        default=None,
        help="effort (torque) limit of the moving fingers' flex and d2, Nm "
        f"(default: each joint's maximum; hold runs {HOLD_EFFORT_NM:g}). The thumb "
        "and wrist keep their maximum",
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
        "--no-data-log",
        action="store_true",
        help="do not record the data log (targets and feedback per joint) in the session",
    )
    parser.add_argument(
        "--yes", action="store_true", help="skip the confirmation prompt"
    )
    args = parser.parse_args()

    modes = [
        flag
        for flag, value in (
            ("--motion-freq", args.motion_freq),
            ("--ramp-velocity", args.ramp_velocity),
            ("--hold", args.hold),
        )
        if value is not None
    ]
    if len(modes) > 1:
        parser.error(f"choose one of {' / '.join(modes)}")
    if args.velocity is not None and (args.ramp_velocity or args.hold is not None):
        parser.error("--velocity is for sine runs only")
    if args.hold is not None:
        if args.hold <= 0:
            parser.error("--hold must be positive")
        if args.friction is None:
            parser.error("--hold needs --friction FRICTION_JSON (from a ramp session)")
        if args.effort is None:
            args.effort = HOLD_EFFORT_NM
        args.motion_freq = []
    if args.ramp_velocity is not None:
        if min(args.ramp_velocity) <= 0 or args.ramp_cycles < 1:
            parser.error("ramp velocities and --ramp-cycles must be positive")
        args.ramp_velocity.sort()  # slowest first: an overshoot stops the sweep early
    elif args.motion_freq is None:
        args.motion_freq = [DEFAULT_MOTION_HZ]
    lo, hi = SINE_ANGLES if args.ramp_velocity is None else RAMP_ANGLES
    args.min_angle = lo if args.min_angle is None else args.min_angle
    args.max_angle = hi if args.max_angle is None else args.max_angle
    if min((args.motion_freq or []) + args.stream_freq) <= 0 or args.duration <= 0:
        parser.error("frequencies and duration must be positive")
    if not 0 <= args.fit_margin < (args.max_angle - args.min_angle) / 2:
        parser.error("--fit-margin must leave part of the swing between the margins")
    if min(args.start_wait, args.wake_wait) < 0:
        parser.error("--start-wait and --wake-wait cannot be negative")
    if not 0 <= args.min_angle < args.max_angle <= 90:
        parser.error("need 0 <= --min-angle < --max-angle <= 90")
    if (
        args.hold is not None
        and not args.min_angle <= args.hold_angle <= args.max_angle
    ):
        parser.error("--hold-angle must lie between --min-angle and --max-angle")
    args.fingers = [finger for finger in FINGERS if finger in args.fingers]
    return args


def main() -> int:
    """Runs every motion/stream frequency combination and saves the results."""
    args = parse_args()
    lo, hi = args.min_angle, args.max_angle

    if args.hold is not None:
        what = (
            f"the selected fingers hold d3 at {args.hold_angle:g} deg with a "
            f"{args.effort:g} Nm torque limit\n  for {args.hold:g} s while you push on them."
        )
    else:
        what = (
            f"d3 (flex) and d2 of the selected fingers swing\n  between {lo:g} and "
            f"{hi:g} degrees. Keep the fingers clear."
        )
    print(PREREQUISITES.format(motion=what))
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
        data_log=False if args.no_data_log else session_dir,
    )
    hand_asleep = True  # False once this script has woken the hand
    pose_sent = False  # True once the thumb's hold angles are in the targets
    interrupted = False  # True once ArtusAPI's own SIGINT handler has run
    stop = StopRequest()  # the first Ctrl+C stops cleanly, see StopRequest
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
        units = {"speed": robot.speed_unit, "effort": robot.effort_unit}
        friction = {}  # hold runs: {joint: {'B', 'Fc'}} to take out of the effort
        if args.hold is not None:
            friction = load_friction(args.friction, units)
            missing = [name for name in moving if name not in friction]
            if missing:
                print(
                    f"No friction values for {', '.join(missing)}: external left empty."
                )
        max_velocity = {name: robot.hand_joints[name].max_velocity for name in moving}
        # session velocity limit; a ramp run replaces it with its own
        velocity = {name: args.velocity or max_velocity[name] for name in moving}
        if args.hold is not None:
            motions = [HoldMotion(lo, hi, args.hold_angle, args.hold)]
        elif args.ramp_velocity:
            motions = [
                RampMotion(lo, hi, v, args.ramp_cycles, d3_joints, d2_joints)
                for v in args.ramp_velocity
            ]
        else:
            motions = [SineMotion(lo, hi, hz, args.duration) for hz in args.motion_freq]
        fastest = max(motions, key=lambda motion: motion.peak_speed)
        limit = min((fastest.velocity or velocity[n]) for n in moving)
        limit = min(limit, *max_velocity.values())
        if fastest.peak_speed > limit:
            print(
                f"WARNING: the fastest motion asks for {fastest.peak_speed:.0f} deg/s, "
                f"above the joints' limit of {limit:g} deg/s: they cannot follow it "
                "fully."
            )

        if stop.requested:
            print("Stopped before the hand was woken.")
            return 130
        hand_asleep = False
        # Start the hand the way artusutil does: send the start command and
        # leave the bus quiet while the hand brings its motors up. Polling the
        # status during the start-up, then commanding the instant it reported
        # ready, left the finger motors without torque on some runs.
        # wait=False: wait=True polls the status at the stream frequency.
        api.wake_up(control_type=3, wait=False)
        print(
            f"Start command sent; leaving the hand alone for {args.wake_wait:g} s ..."
        )
        if stop.sleep(args.wake_wait):
            return 130
        deadline = time.monotonic() + ACTIVE_TIMEOUT_S
        status = api.get_robot_status()
        while (not status or status[0] != "ACTUATOR_ACTIVE") and (
            time.monotonic() < deadline
        ):
            if stop.sleep(0.2):
                return 130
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

        # Start pose: the moving joints where the first run starts, the thumb
        # where it is, everything else at 0, moved at SETUP_VELOCITY. Limits
        # first, then the angles. --effort limits the moving fingers; the
        # thumb and wrist keep their maximum.
        d3_start, d2_start = motions[0].start_pose()
        setup_velocity = {name: SETUP_VELOCITY for name in robot.joint_names}
        setup_velocity.update(finger_limits(args.fingers, SETUP_VELOCITY))
        effort = {name: joint.max_effort for name, joint in robot.hand_joints.items()}
        effort.update(
            finger_limits(
                args.fingers, {name: args.effort or effort[name] for name in moving}
            )
        )
        api.set_joint_targets(
            {
                name: {
                    "target_velocity": setup_velocity[name],
                    "target_effort": effort[name],
                }
                for name in robot.joint_names
            }
        )
        start_pose = {
            name: static.get(name, d3_start if name in d3_joints else d2_start)
            for name in robot.joint_names
        }
        pose_sent = True
        api.set_joint_targets(
            {name: {"target_angle": angle} for name, angle in start_pose.items()}
        )
        print(f"Start pose sent; waiting {args.start_wait:g} s before streaming ...")
        if stop.sleep(args.start_wait):
            return 130

        # Refuse to stream at a hand that did not take the start pose.
        reached = api.get_joint_angles() or {}
        off = {
            name: (start_pose[name], reached.get(name))
            for name in moving
            if reached.get(name) is None
            or abs(reached[name] - start_pose[name]) > START_POSE_TOLERANCE
        }
        if off:
            print(
                "\nThe hand did not move to the start pose, so it is not following "
                f"commands. Joint: (commanded, measured) = {off}"
            )
            print_diagnostics(api)
            return 1

        # The API logs every feedback read at INFO; keep that out of the stream.
        log_level = api.logger.level
        ramp_summaries = []  # completed ramp runs, for the friction fit
        friction_path = os.path.join(session_dir, "friction.json")
        for motion in motions:
            for stream_hz in args.stream_freq:
                run_name = f"{motion.name}_stream_{stream_hz:g}Hz"
                print(f"\nRunning {run_name} ...")
                send_limits(
                    api,
                    "target_velocity",
                    finger_limits(args.fingers, motion.velocity or velocity),
                )
                data_log = api.data_log
                if data_log is not None:
                    data_log.mark(f"{run_name} start")
                    first_row = data_log.row_count
                if isinstance(motion, HoldMotion):
                    print(
                        f"\n>>> PUSH ON THE FINGERS NOW: holding for {motion.duration_s:g} s "
                        f"(torque limit {args.effort:g} Nm). Ctrl+C ends early. <<<"
                    )
                api.logger.setLevel(logging.WARNING)
                try:
                    run = run_stream(
                        api, d3_joints, d2_joints, motion, stream_hz, args, stop
                    )
                finally:
                    api.logger.setLevel(log_level)
                if data_log is not None:
                    data_log.mark(f"{run_name} end")

                external = {
                    name: external_effort(run["rows"], name, friction[name])
                    for name in moving
                    if name in friction
                }
                stem = os.path.join(session_dir, run_name)
                write_csv(
                    stem + ".csv",
                    run,
                    robot.joint_names,
                    d3_joints,
                    d2_joints,
                    static,
                    external,
                )
                summary = summarise(
                    run, motion, d3_joints, d2_joints, units, args.fit_margin, external
                )
                if friction:
                    summary["friction"] = {
                        "file": os.path.abspath(args.friction),
                        "joints": {n: friction[n] for n in moving if n in friction},
                        "sign_smoothing": FRICTION_SIGN_SMOOTHING,
                    }
                if not run["interrupted"]:
                    summary["status_after"] = api.get_robot_status()
                    summary["fault_after"] = api.get_fault_report()
                if data_log is not None:
                    # seq range of this run in data.csv, its start/end marks included
                    summary["data_log"] = {
                        "dir": os.path.relpath(data_log.output_dir, session_dir),
                        "first_seq": first_row - 1,
                        "last_seq": data_log.row_count - 1,
                    }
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
                    report_friction(ramp_summaries, moving, units, friction_path)
                    return 130
                if summary.get("aborted"):
                    print(
                        "\nRamp sweep stopped: the faster velocities would run "
                        "further past the targets. Lower --max-angle / raise "
                        "--min-angle, or the velocities."
                    )
                    report_friction(ramp_summaries, moving, units, friction_path)
                    return 1
                if run["stopped"]:
                    print("\nStopped by Ctrl+C.")
                    report_friction(ramp_summaries, moving, units, friction_path)
                    return 130
                if summary["profile"] == "ramp":
                    ramp_summaries.append(summary)
                if stop.sleep(PAUSE_BETWEEN_RUNS_S):
                    report_friction(ramp_summaries, moving, units, friction_path)
                    return 130
        report_friction(ramp_summaries, moving, units, friction_path)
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
                    # fingers back to open at the setup speed, limits first;
                    # the thumb keeps its hold angle
                    robot = api._robot_handler.robot
                    home = [n for n in robot.joint_names if not n.startswith("thumb_")]
                    limits = {name: SETUP_VELOCITY for name in home}
                    limits.update(finger_limits(FINGERS, SETUP_VELOCITY))
                    send_limits(api, "target_velocity", limits)
                    api.set_joint_targets({name: {"target_angle": 0} for name in home})
                    print("Fingers going home ...")
                    time.sleep(SETUP_SETTLE_S)
                if not hand_asleep:
                    api.sleep()
            finally:
                api.disconnect()


if __name__ == "__main__":
    sys.exit(main())
