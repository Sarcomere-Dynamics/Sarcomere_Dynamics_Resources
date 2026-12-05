# Sarcomere Dynamics Software License Notice
# ------------------------------------------
# This software is developed by Sarcomere Dynamics Inc.
# for use with the ARTUS family of robotic products.
#
# Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.
#
# Licensed under the Sarcomere Dynamics Software License.
# See the LICENSE file in the repository for full details.

"""Line-oriented file writer that keeps formatting and I/O off the control loop.

Shared by the timing recorder and the data logger: the control loop only
appends an item to a list; a background thread turns the items into text
lines and writes them.

With a size cap, a file that would grow past it is rotated: ``data.csv``
becomes ``data.1.csv`` (``data.1.csv`` becomes ``data.2.csv``, ... up to the
backup count; the oldest is overwritten) and a new ``data.csv`` starts with
the header. With no backups the file is truncated and starts over.
"""

import logging
import os
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any


def rotated_path(path: str | Path, index: int) -> Path:
    """Name of the *index*-th older file of *path*: ``data.csv`` -> ``data.<index>.csv``."""
    path = Path(path)
    return path.with_name(f"{path.stem}.{index}{path.suffix}")


class BackgroundWriter:
    """Appends formatted lines to one file from a background thread.

    :meth:`push` is the only call made from the control loop and costs one
    list append under a lock. The thread wakes every ``flush_interval_s``,
    formats the queued items with ``format_item`` and writes them.
    """

    def __init__(
        self,
        path: str | Path,
        format_item: Callable[[Any], str],
        thread_name: str,
        header: str | None = None,
        flush_interval_s: float = 0.5,
        logger: logging.Logger | None = None,
        max_bytes: int | None = None,
        backup_count: int = 1,
    ):
        """Opens *path* for writing and starts the writer thread.

        Args:
            path: File to write. Its directory must exist.
            format_item: Turns one pushed item into its text, newline
                included. Runs on the writer thread.
            thread_name: Name of the writer thread, for debugging.
            header: Text written at the top of the file before any item,
                and again at the top of every file after a rotation.
            flush_interval_s: How often the thread writes to disk.
            logger: Logger for write failures.
            max_bytes: Size cap of the file. An item that would take it
                past the cap rotates the file first. None: no cap.
            backup_count: Older files kept on rotation. 0 truncates the
                file and starts it over.

        Raises:
            ValueError: If ``max_bytes`` is not positive or
                ``backup_count`` is negative.
        """
        if max_bytes is not None and max_bytes <= 0:
            raise ValueError(f"max_bytes must be positive, got {max_bytes}")
        if backup_count < 0:
            raise ValueError(f"backup_count must be >= 0, got {backup_count}")
        self.logger = logger or logging.getLogger(__name__)
        self.path = Path(path)
        self._format_item = format_item
        self._header = header or ""
        self._header_bytes = len(self._header.encode("utf-8"))
        self._max_bytes = max_bytes
        self._backup_count = backup_count
        self._lock = threading.Lock()
        # Held for a whole batch, so a flush() from the caller and the
        # thread's own write cannot interleave and reorder lines.
        self._write_lock = threading.Lock()
        self._pending: list = []
        self._closed = False
        self._file = None
        self._size = 0
        self._open()
        self._stop = threading.Event()
        self._thread = threading.Thread(
            target=self._writer_loop,
            args=(flush_interval_s,),
            name=thread_name,
            daemon=True,
        )
        self._thread.start()

    def push(self, item) -> None:
        """Queues one item for writing. Called from the control loop."""
        with self._lock:
            self._pending.append(item)

    def flush(self) -> None:
        """Writes everything queued so far, on the calling thread."""
        self._write_pending()

    def close(self) -> None:
        """Stops the writer thread, writes the remaining items, closes the file."""
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        self._thread.join(timeout=5)
        self._write_pending()
        self._file.close()
        self._file = None

    def _open(self) -> None:
        """Opens a new, empty file at ``path`` and writes the header."""
        # Stays open until the next rotation or close().
        self._file = open(self.path, "w", encoding="utf-8", newline="")  # noqa: SIM115
        self._file.write(self._header)
        self._size = self._header_bytes

    def _rotate(self) -> None:
        """Shifts the older files up by one, overwriting the oldest, and starts over."""
        self._file.close()
        for index in range(self._backup_count - 1, 0, -1):
            older = rotated_path(self.path, index)
            if older.exists():
                os.replace(older, rotated_path(self.path, index + 1))
        if self._backup_count > 0:
            os.replace(self.path, rotated_path(self.path, 1))
        self._open()

    def _write_item(self, item) -> None:
        """Writes one item, rotating first if it would pass the size cap."""
        text = self._format_item(item)
        if self._max_bytes is not None:
            size = len(text.encode("utf-8"))
            # A file holding only the header is never rotated, so an item
            # larger than the cap is still written once.
            if self._size + size > self._max_bytes and self._size > self._header_bytes:
                self._rotate()
            self._size += size
        self._file.write(text)

    def _writer_loop(self, interval_s: float) -> None:
        while not self._stop.wait(interval_s):
            self._write_pending(yield_between=True)

    def _write_pending(self, yield_between: bool = False) -> None:
        """Writes the queued items to the file.

        Args:
            yield_between: Give up the interpreter lock after every item.
                The background thread does this so the control loop never
                waits for more than one item to be formatted; formatting a
                whole batch in one go would stall it for milliseconds.
        """
        with self._write_lock:
            with self._lock:
                batch, self._pending = self._pending, []
            if not batch or self._file is None:
                return
            try:
                for item in batch:
                    self._write_item(item)
                    if yield_between:
                        time.sleep(0)
                self._file.flush()
            except (OSError, ValueError) as e:
                self.logger.error(f"Log write failed ({self.path}): {e}")
