# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

"""Structured data log: targets and feedback as a table, one column per joint and quantity.

This is the robot's data, not the communication: the timing log
(:mod:`artusapi.debug.timing_recorder`) records how each Modbus transaction
went, the text log records what the API did. The data log records the
values, as a CSV file a spreadsheet or ``pandas.read_csv`` opens directly.

A session directory holds:

- ``data.csv``: one row per bus transaction that carried data, plus one per
  :meth:`DataLogger.mark`. A row fills only the columns that transaction
  carried (a position read fills ``feedback.position.*``); the rest are
  empty. Values read in different transactions were sampled at different
  times, so they are not merged into one row. ``df.ffill()`` gives the
  latest known value of every column on every row.
- ``data.1.csv`` ... ``data.<backup_count>.csv``: older rows, once
  ``data.csv`` reached the size cap (``max_size_mb``). Rotation overwrites
  the oldest file, so the session holds the most recent data in at most
  ``(backup_count + 1) * max_size_mb``. Each file has the header row.
- ``schema.json``: the robot, the clock anchor and every column's source,
  quantity, channel and unit.
"""

import csv
import io
import json
import logging
import time
from collections.abc import Callable
from dataclasses import asdict
from pathlib import Path

from ..common.background_writer import BackgroundWriter, rotated_path
from .schema import LEADING_COLUMNS, LogLayout

DATA_FILE_NAME = "data.csv"
SCHEMA_FILE_NAME = "schema.json"
DEFAULT_OUTPUT_DIR = "./artus_data_logs"
LOG_FORMAT_VERSION = 1
# Size cap of data.csv and older files kept when it is reached. At 500 Hz
# on a Dex a file fills about 130 kB/s, so 100 MB is roughly 13 minutes.
DEFAULT_MAX_SIZE_MB = 100
DEFAULT_BACKUP_COUNT = 1
BYTES_PER_MB = 1_000_000

NS_PER_S = 1_000_000_000


class DataLogger:
    """Writes targets and feedback of one session to ``data.csv``.

    The control loop calls :meth:`record` once per transaction. That costs
    one clock read and one list append; laying the values out into a row
    and writing it happen on a background thread.

    Attributes:
        layout: The :class:`~artusapi.data_log.schema.LogLayout` of the
            robot: its columns and where each value list lands.
        output_dir: The session directory.
        clock_anchor: One reading of the perf-counter and wall clocks taken
            together, to place rows on wall-clock time.
    """

    def __init__(
        self,
        robot,
        output_dir: str | Path,
        meta: dict | None = None,
        flush_interval_s: float = 0.5,
        clock: Callable[[], int] = time.perf_counter_ns,
        logger: logging.Logger | None = None,
        max_size_mb: float | None = DEFAULT_MAX_SIZE_MB,
        backup_count: int = DEFAULT_BACKUP_COUNT,
    ):
        """Writes ``schema.json`` and opens ``data.csv``.

        Args:
            robot: The connected robot model (``ArtusBase`` subclass); its
                joints, fingertip sensors and units decide the columns.
            output_dir: Session directory; created if needed.
            meta: Extra session description stored in ``schema.json``
                (robot type, hand, communication frequency, ...).
            flush_interval_s: How often the background thread writes to disk.
            clock: Monotonic clock returning integer nanoseconds.
            logger: Logger for write failures.
            max_size_mb: Size cap of ``data.csv`` in MB (10^6 bytes). A row
                that would take it past the cap moves it to ``data.1.csv``
                first. None: no cap.
            backup_count: Older files kept (``data.1.csv`` newest). The
                oldest is overwritten. 0: ``data.csv`` is truncated and
                starts over.

        Raises:
            ValueError: If ``max_size_mb`` is not positive or
                ``backup_count`` is negative.
        """
        if max_size_mb is not None and max_size_mb * BYTES_PER_MB < 1:
            raise ValueError(f"max_size_mb must be positive, got {max_size_mb}")
        self.logger = logger or logging.getLogger(__name__)
        self.layout = LogLayout(robot)
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._clock = clock
        self._seq = 0
        self._closed = False
        self.clock_anchor = {
            "perf_counter_ns": clock(),
            "unix_time_ns": time.time_ns(),
        }

        schema = {
            "format_version": LOG_FORMAT_VERSION,
            "clock": "time.perf_counter_ns",
            "clock_anchor": self.clock_anchor,
            "files": {
                DATA_FILE_NAME: "One row per bus transaction that carried data, "
                "or per mark(). Empty cells: not carried by that transaction.",
                rotated_path(DATA_FILE_NAME, 1).name: "Older rows, once "
                f"{DATA_FILE_NAME} reached max_size_mb; higher numbers are older.",
            },
            "max_size_mb": max_size_mb,
            "backup_count": backup_count,
            "leading_columns": LEADING_COLUMNS,
            "columns": [asdict(column) for column in self.layout.columns],
        }
        schema.update(meta or {})
        with open(self.output_dir / SCHEMA_FILE_NAME, "w", encoding="utf-8") as f:
            json.dump(schema, f, indent=2, default=str)

        # Used by the writer thread only (and by flush/close, which the
        # writer serialises with it).
        self._line = io.StringIO()
        self._csv = csv.writer(self._line, lineterminator="\n")
        self._width = len(self.layout.columns)
        self._writer = BackgroundWriter(
            self.output_dir / DATA_FILE_NAME,
            format_item=self._format_row,
            thread_name="artus-data-writer",
            header=self._format_cells([*LEADING_COLUMNS, *self.layout.column_names]),
            flush_interval_s=flush_interval_s,
            logger=self.logger,
            max_bytes=None if max_size_mb is None else int(max_size_mb * BYTES_PER_MB),
            backup_count=backup_count,
        )

    # ------------------------------------------------------------------
    # Recording (called from the control loop)
    # ------------------------------------------------------------------

    def record(
        self,
        target_field: str | None = None,
        targets: list | None = None,
        feedback_key: str | None = None,
        feedback: list | None = None,
    ) -> None:
        """Logs one finished transaction as one row.

        Args:
            target_field: ``position``, ``velocity`` or ``effort``, when the
                transaction wrote targets.
            targets: The values written, one per joint in joint order.
            feedback_key: ModbusMap key of the feedback block read.
            feedback: Decoded values read, in bus order. Blocks that are not
                data (status, error and fault registers) are ignored.
        """
        blocks = []
        if targets is not None:
            blocks.append((self.layout.target_blocks[target_field], targets))
        if feedback is not None:
            block = self.layout.feedback_blocks.get(feedback_key)
            if block is not None:
                blocks.append((block, feedback))
        if blocks:
            self._push(blocks, None)

    def mark(self, label: str) -> None:
        """Adds an event row, on the same clock as the data rows.

        Use it to line the data up with the task: episode start and end, a
        change of grasp, a camera frame id.

        Args:
            label: Text stored in the ``event`` column.
        """
        self._push((), label)

    @property
    def row_count(self) -> int:
        """Rows recorded so far, event rows included."""
        return self._seq

    def _push(self, blocks, event) -> None:
        self._writer.push((self._seq, self._clock(), blocks, event))
        self._seq += 1

    # ------------------------------------------------------------------
    # Output
    # ------------------------------------------------------------------

    def _format_cells(self, cells: list) -> str:
        """One CSV line from a list of cells."""
        self._line.seek(0)
        self._line.truncate()
        self._csv.writerow(cells)
        return self._line.getvalue()

    def _format_row(self, item) -> str:
        """Lays one recorded item out as a full CSV row. Runs on the writer thread."""
        seq, t_ns, blocks, event = item
        row = [""] * self._width
        for block, values in blocks:
            for offset, value in zip(range(block.count), values):
                if value is not None:
                    row[block.start + offset] = value
        time_s = f"{(t_ns - self.clock_anchor['perf_counter_ns']) / NS_PER_S:.6f}"
        return self._format_cells([seq, t_ns, time_s, event or "", *row])

    def flush(self) -> None:
        """Writes everything recorded so far to disk."""
        self._writer.flush()

    def close(self) -> None:
        """Stops the writer thread and writes the remaining rows."""
        if self._closed:
            return
        self._closed = True
        self._writer.close()


def _parse_cell(text: str):
    """A CSV cell as int, float or None (empty)."""
    if text == "":
        return None
    try:
        return int(text)
    except ValueError:
        return float(text)


def load_data_log(path: str | Path) -> tuple[dict, list[dict]]:
    """Loads a recorded data log without pandas.

    With pandas, ``pandas.read_csv(<session>/data.csv)`` reads the same file;
    concatenate :func:`data_files` in order to include rotated ones.

    Args:
        path: Session directory, or the ``data.csv`` file inside it.

    Returns:
        Tuple of the ``schema.json`` contents and the rows, oldest first
        across the rotated files. Each row is a dict keyed by column name;
        numbers are int or float, empty cells None, ``event`` a string or
        None.
    """
    path = Path(path)
    session_dir = path if path.is_dir() else path.parent
    with open(session_dir / SCHEMA_FILE_NAME, encoding="utf-8") as f:
        schema = json.load(f)
    rows = []
    for data_file in data_files(session_dir):
        with open(data_file, encoding="utf-8", newline="") as f:
            for raw in csv.DictReader(f):
                event = raw.pop("event")
                row = {name: _parse_cell(text) for name, text in raw.items()}
                row["event"] = event or None
                rows.append(row)
    return schema, rows


def data_files(session_dir: str | Path) -> list[Path]:
    """The session's data files, oldest first: ``data.<n>.csv`` ... ``data.1.csv``, ``data.csv``.

    Args:
        session_dir: The session directory.

    Returns:
        Paths of the files that exist.
    """
    current = Path(session_dir) / DATA_FILE_NAME
    older = []
    index = 1
    while rotated_path(current, index).exists():
        older.append(rotated_path(current, index))
        index += 1
    return [*reversed(older), current]
