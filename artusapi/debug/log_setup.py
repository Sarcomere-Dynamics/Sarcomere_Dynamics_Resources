"""Logger setup for the ArtusAPI package.

By default the package logger writes to the console inside the log call, so
its lines stay in order with the program's own prints and prompts.

With ``logging.threaded: true`` in the configuration, and always while a
timing session is being recorded, every record goes to a queue instead and a
background thread writes it to the console and to ``artus.log`` in the
session's directory. A log call in the control loop then costs one queue put,
not a console or disk write.

Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

import atexit
import logging
import logging.handlers
import queue
import threading
import time
from pathlib import Path

SESSION_LOG_FILE_NAME = "artus.log"

# perf_ns is the same clock as the timing records (time.perf_counter_ns()),
# taken when the message was logged, so a line can be placed among them.
SESSION_LOG_FORMAT = "%(perf_ns)d %(asctime)s %(name)s %(levelname)s %(message)s"


class _StampingQueueHandler(logging.handlers.QueueHandler):
    """Queue handler that timestamps the record and leaves formatting for later.

    The stock handler formats the message on the calling thread so the record
    can be pickled. The queue here never leaves the process, so the record is
    passed on as it is and the listener thread does that work.
    """

    def prepare(self, record: logging.LogRecord) -> logging.LogRecord:
        record.perf_ns = time.perf_counter_ns()
        return record


class _LoggerOutput:
    """The console handler of one logger and, when threaded, its queue and thread."""

    def __init__(self, logger: logging.Logger, level: int, fmt: str):
        self.logger = logger
        self._lock = threading.Lock()
        self._session_handlers: dict[Path, logging.Handler] = {}
        # What the YAML asked for; a timing session turns threading on for
        # its own duration and then comes back to this.
        self.threaded_by_config = False

        self.console = logging.StreamHandler()
        self.console.setLevel(level)
        self.console.setFormatter(logging.Formatter(fmt))

        self.queue: queue.SimpleQueue = queue.SimpleQueue()
        self.queue_handler = _StampingQueueHandler(self.queue)
        self.listener: logging.handlers.QueueListener | None = None
        logger.addHandler(self.console)

    @property
    def threaded(self) -> bool:
        """True while output runs on the background thread."""
        return self.listener is not None

    def set_threaded(self, threaded: bool) -> None:
        """Moves the output onto the background thread, or back off it.

        Direct output keeps log lines in order with the program's own
        ``print()`` and ``input()`` calls. Threaded output keeps console and
        file writes out of a control loop, at the price of that ordering.
        """
        with self._lock:
            if threaded == self.threaded:
                return
            if threaded:
                self.logger.removeHandler(self.console)
                self.listener = logging.handlers.QueueListener(
                    self.queue,
                    self.console,
                    *self._session_handlers.values(),
                    respect_handler_level=True,
                )
                self.listener.start()
                self.logger.addHandler(self.queue_handler)
            else:
                self.logger.removeHandler(self.queue_handler)
                self.listener.stop()  # drains the queue, then joins the thread
                self.listener = None
                self.logger.addHandler(self.console)

    def flush(self) -> None:
        """Blocks until every record logged so far has been written."""
        with self._lock:
            if self.listener is not None:
                self.listener.stop()
                self.listener.start()

    def add_session_file(self, session_dir: Path) -> Path:
        path = Path(session_dir) / SESSION_LOG_FILE_NAME
        handler = logging.FileHandler(path, encoding="utf-8")
        handler.setFormatter(logging.Formatter(SESSION_LOG_FORMAT))
        self.set_threaded(False)
        self._session_handlers[path] = handler
        self.set_threaded(True)
        return path

    def remove_session_file(self, path: Path) -> None:
        handler = self._session_handlers.get(Path(path))
        if handler is None:
            return
        self.set_threaded(False)
        del self._session_handlers[Path(path)]
        handler.close()
        self.set_threaded(self.threaded_by_config or bool(self._session_handlers))

    def stop(self) -> None:
        """Writes what is left and stops the thread (interpreter exit)."""
        self.set_threaded(False)


_outputs: dict[str, _LoggerOutput] = {}


def setup_logger(
    name: str, level: int, fmt: str, threaded: bool = False
) -> logging.Logger:
    """Returns the package logger with its console output set up.

    The first call for *name* attaches the console handler; later calls only
    update the level and the threading choice. A logger that already has
    handlers of its own (set up by the application) is left as it is.

    Args:
        name: Logger name.
        level: Logging level for the logger and its console output.
        fmt: Console format string.
        threaded: Write on a background thread instead of inside the log
            call. Off by default so log lines stay in order with the
            program's own prints and prompts. A timing session always turns
            it on while it is recording.

    Returns:
        The configured logger.
    """
    logger = logging.getLogger(name)
    logger.setLevel(level)
    if name not in _outputs and not logger.handlers:
        _outputs[name] = output = _LoggerOutput(logger, level, fmt)
        atexit.register(output.stop)
    output = _outputs.get(name)
    if output is not None:
        output.threaded_by_config = threaded
        output.set_threaded(threaded or bool(output._session_handlers))
    return logger


def start_session_log(logger: logging.Logger, session_dir: str | Path) -> Path | None:
    """Also writes *logger*'s messages to ``artus.log`` in *session_dir*.

    Output moves to the background thread until :func:`stop_session_log`.

    Args:
        logger: Logger returned by :func:`setup_logger`.
        session_dir: Existing timing session directory.

    Returns:
        Path of the log file, or None if *logger* was supplied by the
        application: its handlers are the application's to decide.
    """
    output = _outputs.get(logger.name)
    if output is None or output.logger is not logger:
        return None
    return output.add_session_file(Path(session_dir))


def stop_session_log(logger: logging.Logger, path: str | Path | None) -> None:
    """Writes the remaining messages to a session log and closes it.

    Args:
        logger: Logger passed to :func:`start_session_log`.
        path: Path it returned; None does nothing.
    """
    output = _outputs.get(logger.name)
    if output is not None and path is not None:
        output.remove_session_file(Path(path))


def flush_logger(logger: logging.Logger) -> None:
    """Blocks until everything *logger* has logged so far is written out."""
    output = _outputs.get(logger.name)
    if output is not None:
        output.flush()
