"""Timing recorder for the host control loop.

Records one entry per Modbus transaction: when the caller asked for it, when
the rate limiter released it, when it went on the bus and when the reply came
back, together with the targets sent and the feedback received. The result is
a time-aligned command/feedback log for measuring the achieved control
frequency and for use as training data.

Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

import json
import logging
import threading
import time
from array import array
from collections.abc import Callable
from pathlib import Path

META_FILE_NAME = "meta.json"
LOG_FILE_NAME = "timing.jsonl"
DEFAULT_OUTPUT_DIR = "./artus_timing_logs"
LOG_FORMAT_VERSION = 1

NS_PER_S = 1_000_000_000

# Every transaction record carries all of these keys; a value that does not
# apply to that transaction is null. Times are perf_counter_ns() readings.
RECORD_FIELDS = {
    "kind": "'txn' for a Modbus transaction, 'event' for a mark() entry.",
    "seq": "Record number within the session.",
    "cycle_id": "Number of the API call that issued the transaction; one call can issue several.",
    "op": "'write' (FC 0x06/0x10), 'read' (FC 0x03) or 'readwrite' (FC 0x17).",
    "reg_key": "ModbusMap name of the feedback block that was read.",
    "target_field": "'position', 'velocity' or 'force' for a target write.",
    "write_start": "First register written.",
    "read_start": "First register read.",
    "read_count": "Number of registers read.",
    "t_call": "The API method was entered.",
    "t_wait": "The rate limiter was entered (before t_call if the caller waited before the API call).",
    "t_deadline": "Slot the rate limiter had scheduled for this transaction.",
    "t_release": "The rate limiter returned.",
    "t_tx": "The request was handed to the Modbus client.",
    "t_rx": "The Modbus client returned with the reply (after any retries).",
    "t_done": "Decoding of the reply finished.",
    "period_ns": "t_tx minus the previous t_tx of the same op/reg_key/target_field stream.",
    "lateness_ns": "t_release - t_deadline.",
    "rtt_ns": "t_rx - t_tx: request/reply round trip, including retries.",
    "pack_ns": "t_wait minus the start of this step (t_call, or the previous transaction of the cycle).",
    "decode_ns": "t_done - t_rx.",
    "overrun": "The caller was over a period late, so the limiter restarted its schedule.",
    "attempts": "Tries the Modbus client needed (1 = no retry).",
    "ok": "The transaction succeeded.",
    "error": "Exception text when it did not.",
    "status": "Raw status register (actuator state in the low nibble) when it was read.",
    "targets": "Joint targets sent, in joint order, in API units.",
    "write_values": "Raw register values written.",
    "read_values": "Raw register values read.",
    "feedback": "Decoded feedback, in bus order.",
    "fb_repeat": "read_values equal the previous read of the same block: the hand had no new sample.",
    "hand_ts_us": "Reserved: hand-side timestamp of the feedback sample. Always null for now.",
    "hand_fb_seq": "Reserved: hand-side feedback sequence number. Always null for now.",
}


def _percentile(sorted_values, fraction: float):
    """Nearest-rank percentile of an already sorted sequence."""
    if not sorted_values:
        return None
    index = min(len(sorted_values) - 1, round(fraction * (len(sorted_values) - 1)))
    return sorted_values[index]


def _stats_ns(values) -> dict | None:
    """Summarises nanosecond samples as microsecond statistics."""
    count = len(values)
    if count == 0:
        return None
    ordered = sorted(values)
    mean = sum(ordered) / count
    variance = sum((v - mean) ** 2 for v in ordered) / count
    return {
        "count": count,
        "mean_us": mean / 1000,
        "std_us": variance**0.5 / 1000,
        "min_us": ordered[0] / 1000,
        "p50_us": _percentile(ordered, 0.50) / 1000,
        "p95_us": _percentile(ordered, 0.95) / 1000,
        "p99_us": _percentile(ordered, 0.99) / 1000,
        "max_us": ordered[-1] / 1000,
    }


class _Stream:
    """Running totals for one op/reg_key/target_field stream."""

    __slots__ = ("count", "periods", "t_first", "t_last")

    def __init__(self):
        self.count = 0
        self.t_first = 0
        self.t_last = 0
        self.periods = array("q")


class TimingRecorder:
    """Collects per-transaction timing records and writes them to disk.

    The control loop only fills a dict and appends it to a list. Formatting
    and file I/O happen on a background thread, or in :meth:`close`.

    A record is built in steps as a transaction moves through the API:
    :meth:`begin_cycle` -> :meth:`note_wait` -> :meth:`begin_transaction` ->
    :meth:`end_transaction` -> :meth:`annotate`. Only the transaction steps
    are required; the others add fields when the caller has them.
    """

    def __init__(
        self,
        output_dir: str | Path | None = None,
        record_payloads: bool = True,
        meta: dict | None = None,
        keep_in_memory: bool | None = None,
        flush_interval_s: float = 0.5,
        clock: Callable[[], int] = time.perf_counter_ns,
        logger: logging.Logger | None = None,
    ):
        """Starts a recording session.

        Args:
            output_dir: Directory for ``meta.json`` and ``timing.jsonl``. It
                is created if needed. None keeps the records in memory only.
            record_payloads: Store targets, feedback and raw register values
                with each record, not only the timing.
            meta: Session description written to ``meta.json`` (robot type,
                joint names, configured frequency, ...).
            keep_in_memory: Keep every record in :attr:`records`. Defaults to
                True only when there is no ``output_dir``.
            flush_interval_s: How often the background thread writes to disk.
            clock: Monotonic clock returning integer nanoseconds.
            logger: Logger for recorder problems.
        """
        self.logger = logger or logging.getLogger(__name__)
        self.record_payloads = record_payloads
        self._clock = clock
        self.output_dir = Path(output_dir) if output_dir is not None else None
        self._keep = (
            (self.output_dir is None) if keep_in_memory is None else keep_in_memory
        )
        self.records: list[dict] = []

        self._lock = threading.Lock()
        self._pending: list[dict] = []
        self._current: dict | None = None
        self._seq = 0
        self._cycle_id = 0
        self._cycle_t_call: int | None = None
        self._step_start: int | None = None
        self._wait: tuple | None = None
        self._tx_attempts_source = None

        self._streams: dict[tuple, _Stream] = {}
        self._rtt = array("q")
        self._lateness = array("q")
        self._last_read: dict[tuple, list] = {}
        self._overruns = 0
        self._retries = 0
        self._failures = 0
        self._reads = 0
        self._repeats = 0

        # One reading of both clocks, so records can be placed on wall-clock
        # time next to data from other sensors.
        self.clock_anchor = {
            "perf_counter_ns": clock(),
            "unix_time_ns": time.time_ns(),
        }

        self._file = None
        self._closed = False
        self._stop = threading.Event()
        self._thread = None
        if self.output_dir is not None:
            self.output_dir.mkdir(parents=True, exist_ok=True)
            header = {
                "format_version": LOG_FORMAT_VERSION,
                "clock": "time.perf_counter_ns",
                "clock_anchor": self.clock_anchor,
                "record_payloads": record_payloads,
                "files": {
                    LOG_FILE_NAME: "One JSON record per Modbus transaction or mark() event.",
                    "artus.log": "Text log of the session. The first column is perf_counter_ns, "
                    "the clock of the timing records. Absent if the application supplied its own logger.",
                },
                "fields": RECORD_FIELDS,
            }
            header.update(meta or {})
            with open(self.output_dir / META_FILE_NAME, "w", encoding="utf-8") as f:
                json.dump(header, f, indent=2, default=str)
            # Stays open for the whole session; close() closes it.
            self._file = open(  # noqa: SIM115
                self.output_dir / LOG_FILE_NAME, "w", encoding="utf-8"
            )
            self._thread = threading.Thread(
                target=self._writer_loop,
                args=(flush_interval_s,),
                name="artus-timing-writer",
                daemon=True,
            )
            self._thread.start()

    # ------------------------------------------------------------------
    # Recording steps (called from the control loop)
    # ------------------------------------------------------------------

    def begin_cycle(self) -> int:
        """Marks the entry of an API call; its transactions share a cycle id.

        Returns:
            The new cycle id.
        """
        self._commit()
        self._cycle_id += 1
        self._cycle_t_call = self._step_start = self._clock()
        return self._cycle_id

    def note_wait(self, t_wait: int, wait_result) -> None:
        """Stores the rate limiter's result for the next transaction.

        Args:
            t_wait: Time the limiter was entered.
            wait_result: The limiter's ``WaitResult``.
        """
        self._wait = (
            t_wait,
            wait_result.deadline_ns,
            wait_result.release_ns,
            wait_result.overrun,
        )

    def begin_transaction(
        self,
        op: str,
        write_start: int | None = None,
        write_values: list | None = None,
        read_start: int | None = None,
        read_count: int | None = None,
        reg_key: str | None = None,
    ) -> None:
        """Opens a record just before the request goes to the Modbus client.

        Args:
            op: 'write', 'read' or 'readwrite'.
            write_start: First register written.
            write_values: Raw register values written.
            read_start: First register read.
            read_count: Number of registers read.
            reg_key: ModbusMap name of the block being read, if known.
        """
        self._commit()
        record = dict.fromkeys(RECORD_FIELDS)
        record["kind"] = "txn"
        record["seq"] = self._seq
        self._seq += 1
        record["op"] = op
        record["reg_key"] = reg_key
        record["write_start"] = write_start
        record["read_start"] = read_start
        record["read_count"] = read_count
        if self.record_payloads and write_values is not None:
            record["write_values"] = list(write_values)

        if self._cycle_t_call is not None:
            record["cycle_id"] = self._cycle_id
            record["t_call"] = self._cycle_t_call
        if self._wait is not None:
            t_wait, deadline, release, overrun = self._wait
            self._wait = None
            record["t_wait"] = t_wait
            record["t_deadline"] = deadline
            record["t_release"] = release
            record["lateness_ns"] = release - deadline
            record["overrun"] = overrun
            # A caller may also wait first and then enter the API call
            # (wait_for_com_freq() before a read); there is no pack time then.
            if self._step_start is not None and t_wait >= self._step_start:
                record["pack_ns"] = t_wait - self._step_start
            self._lateness.append(release - deadline)
            if overrun:
                self._overruns += 1

        self._current = record
        record["t_tx"] = self._clock()

    def end_transaction(
        self,
        ok: bool,
        read_values=None,
        attempts: int | None = None,
        error: str | None = None,
    ) -> None:
        """Closes the timing of the open record when the client returns.

        Args:
            ok: Whether the transaction succeeded.
            read_values: Raw register values read (an int for one register).
            attempts: Tries the Modbus client needed.
            error: Exception text for a failed transaction.
        """
        t_rx = self._clock()
        record = self._current
        if record is None:
            return
        record["t_rx"] = t_rx
        record["rtt_ns"] = t_rx - record["t_tx"]
        record["ok"] = ok
        record["error"] = error
        record["attempts"] = attempts
        self._rtt.append(record["rtt_ns"])
        if not ok:
            self._failures += 1
        if attempts is not None and attempts > 1:
            self._retries += attempts - 1

        if ok and read_values is not None:
            values = (
                [read_values] if isinstance(read_values, int) else list(read_values)
            )
            block = (record["read_start"], record["read_count"])
            record["fb_repeat"] = self._last_read.get(block) == values
            self._last_read[block] = values
            self._reads += 1
            if record["fb_repeat"]:
                self._repeats += 1
            if self.record_payloads:
                record["read_values"] = values
        # Until annotate() runs, the next step of the cycle starts here.
        self._step_start = t_rx

    def annotate(self, **fields) -> None:
        """Adds API-level fields to the last transaction and stamps ``t_done``.

        Args:
            **fields: Any of ``reg_key``, ``target_field``, ``targets``,
                ``feedback``, ``status``. ``targets`` and ``feedback`` are
                dropped when payload recording is off.
        """
        record = self._current
        if record is None:
            return
        if not self.record_payloads:
            fields.pop("targets", None)
            fields.pop("feedback", None)
        record.update(fields)
        record["t_done"] = self._step_start = self._clock()
        if record["t_rx"] is not None:
            record["decode_ns"] = record["t_done"] - record["t_rx"]

    def mark(self, label: str, **fields) -> None:
        """Records a user event on the same clock as the transactions.

        Use it for anything the timing should later be lined up with: episode
        start and end, a camera frame id, a change of task.

        Args:
            label: Name of the event.
            **fields: Extra JSON-serialisable values stored with it.
        """
        self._commit()
        record = {
            "kind": "event",
            "seq": self._seq,
            "t": self._clock(),
            "label": label,
        }
        record.update(fields)
        self._seq += 1
        self._push(record)

    # ------------------------------------------------------------------
    # Output
    # ------------------------------------------------------------------

    def _commit(self) -> None:
        """Finishes the open record and queues it for writing."""
        record = self._current
        if record is None:
            return
        self._current = None
        if record["t_rx"] is None:
            # begin_transaction without end_transaction: nothing was measured.
            return

        key = (record["op"], record["reg_key"], record["target_field"])
        stream = self._streams.get(key)
        if stream is None:
            stream = self._streams[key] = _Stream()
            stream.t_first = record["t_tx"]
        else:
            record["period_ns"] = record["t_tx"] - stream.t_last
            stream.periods.append(record["period_ns"])
        stream.t_last = record["t_tx"]
        stream.count += 1
        self._push(record)

    def _push(self, record: dict) -> None:
        if self._keep:
            self.records.append(record)
        if self._file is not None:
            with self._lock:
                self._pending.append(record)

    def _writer_loop(self, interval_s: float) -> None:
        while not self._stop.wait(interval_s):
            self._write_pending(yield_between=True)

    def _write_pending(self, yield_between: bool = False) -> None:
        """Writes the queued records to the log file.

        Args:
            yield_between: Give up the interpreter lock after every record.
                The background thread does this so the control loop never
                waits for more than one record to be formatted; formatting a
                whole batch in one go would stall it for milliseconds.
        """
        with self._lock:
            batch, self._pending = self._pending, []
        if not batch or self._file is None:
            return
        try:
            for record in batch:
                self._file.write(json.dumps(record, default=str) + "\n")
                if yield_between:
                    time.sleep(0)
            self._file.flush()
        except (OSError, ValueError) as e:
            self.logger.error(f"Timing log write failed: {e}")

    def flush(self) -> None:
        """Writes everything recorded so far to disk."""
        self._commit()
        self._write_pending()

    def close(self) -> None:
        """Stops the writer thread and writes the remaining records."""
        if self._closed:
            return
        self._closed = True
        self._commit()
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
        self._write_pending()
        if self._file is not None:
            self._file.close()
            self._file = None

    # ------------------------------------------------------------------
    # Summary
    # ------------------------------------------------------------------

    def reset_summary(self) -> None:
        """Restarts the statistics behind :meth:`summary`.

        The log itself is not affected. Use it between phases that should be
        summarised separately, such as the steps of a rate sweep.
        """
        self._commit()
        self._streams.clear()
        self._rtt = array("q")
        self._lateness = array("q")
        self._overruns = self._retries = self._failures = 0
        self._reads = self._repeats = 0

    def summary(self) -> dict:
        """Summarises the session so far, or since :meth:`reset_summary`.

        Returns:
            Dict with the transaction count, round-trip and lateness
            statistics (microseconds), overrun, retry and failure counts, the
            share of reads that returned unchanged feedback, and per-stream
            achieved frequency and period statistics.
        """
        self._commit()
        streams = {}
        for (op, reg_key, target_field), s in self._streams.items():
            name = "/".join(str(p) for p in (op, target_field, reg_key) if p)
            span_ns = s.t_last - s.t_first
            streams[name] = {
                "count": s.count,
                "achieved_hz": (s.count - 1) * NS_PER_S / span_ns
                if span_ns > 0
                else None,
                "period": _stats_ns(s.periods),
            }
        return {
            "transactions": len(self._rtt),
            "failures": self._failures,
            "retries": self._retries,
            "overruns": self._overruns,
            "rtt": _stats_ns(self._rtt),
            "lateness": _stats_ns(self._lateness),
            "feedback_reads": self._reads,
            "feedback_repeat_ratio": self._repeats / self._reads
            if self._reads
            else None,
            "streams": streams,
        }

    def format_summary(self) -> str:
        """Returns :meth:`summary` as a short multi-line text block."""
        s = self.summary()

        def line(label, stats):
            if stats is None:
                return f"  {label}: no samples"
            return (
                f"  {label}: mean {stats['mean_us']:.0f} us, std {stats['std_us']:.0f} us, "
                f"p50 {stats['p50_us']:.0f}, p95 {stats['p95_us']:.0f}, "
                f"p99 {stats['p99_us']:.0f}, max {stats['max_us']:.0f} us"
            )

        out = [
            (
                f"Timing summary: {s['transactions']} transactions, {s['failures']} failed, "
                f"{s['retries']} retries, {s['overruns']} overruns"
            ),
            line("round trip", s["rtt"]),
            line("limiter lateness", s["lateness"]),
        ]
        if s["feedback_repeat_ratio"] is not None:
            out.append(
                f"  unchanged feedback: {100 * s['feedback_repeat_ratio']:.1f}% "
                f"of {s['feedback_reads']} reads"
            )
        for name, stream in s["streams"].items():
            hz = stream["achieved_hz"]
            rate = f"{hz:.1f} Hz" if hz is not None else "n/a"
            out.append(f"  [{name}] {stream['count']} transactions at {rate}")
            if stream["period"] is not None:
                out.append("  " + line("period", stream["period"]))
        return "\n".join(out)


def new_session_dir(base_dir: str | Path | None = None) -> Path:
    """Returns a new, not yet existing session directory under *base_dir*.

    Args:
        base_dir: Parent directory. Defaults to ``./artus_timing_logs``.

    Returns:
        ``<base_dir>/session-YYYYmmdd-HHMMSS``, with a numeric suffix if a
        session was already started in the same second.
    """
    base = Path(base_dir if base_dir is not None else DEFAULT_OUTPUT_DIR)
    stem = time.strftime("session-%Y%m%d-%H%M%S")
    path = base / stem
    suffix = 1
    while path.exists():
        suffix += 1
        path = base / f"{stem}-{suffix}"
    return path


def load_timing_log(path: str | Path) -> tuple[dict, list[dict]]:
    """Loads a recorded session.

    Args:
        path: Session directory, or the ``timing.jsonl`` file inside it.

    Returns:
        Tuple of the ``meta.json`` contents and the list of records.
    """
    path = Path(path)
    session_dir = path if path.is_dir() else path.parent
    with open(session_dir / META_FILE_NAME, encoding="utf-8") as f:
        meta = json.load(f)
    with open(session_dir / LOG_FILE_NAME, encoding="utf-8") as f:
        records = [json.loads(line) for line in f if line.strip()]
    return meta, records
