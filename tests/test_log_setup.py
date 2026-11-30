"""Tests for artusapi.debug.log_setup (queue-based logger output)."""

from __future__ import annotations

import io
import logging
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from artusapi.debug import log_setup
from artusapi.debug.log_setup import (
    flush_logger,
    setup_logger,
    start_session_log,
    stop_session_log,
)


class TestLogSetup(unittest.TestCase):
    """Console and session-file output through the background thread."""

    def setUp(self):
        self.name = f"artus-test-{id(self)}"
        self.console = io.StringIO()
        with patch("sys.stderr", self.console):
            self.logger = setup_logger(
                self.name, logging.INFO, "%(levelname)s %(message)s", threaded=True
            )

    def tearDown(self):
        output = log_setup._outputs.pop(self.name)
        output.stop()
        self.logger.removeHandler(output.console)

    def test_console_output_goes_through_the_queue(self):
        """Verifies the logger's only handler is the queue and messages reach the console."""
        self.assertEqual(len(self.logger.handlers), 1)
        self.assertIsInstance(self.logger.handlers[0], logging.handlers.QueueHandler)
        self.logger.info("hello %s", "hand")
        self.logger.debug("below the level")
        flush_logger(self.logger)
        self.assertEqual(self.console.getvalue(), "INFO hello hand\n")

    def test_setup_is_idempotent(self):
        """Verifies a second setup adds no handler and only updates the level."""
        again = setup_logger(self.name, logging.DEBUG, "%(message)s", threaded=True)
        self.assertIs(again, self.logger)
        self.assertEqual(len(self.logger.handlers), 1)
        self.assertEqual(self.logger.level, logging.DEBUG)

    def test_log_call_does_not_write_on_the_calling_thread(self):
        """Verifies the handler's write happens on the listener thread."""
        writers = []
        real_write = self.console.write
        self.console.write = lambda text: (
            writers.append(threading.current_thread().name),
            real_write(text),
        )[1]
        self.logger.info("x")
        flush_logger(self.logger)
        self.assertTrue(writers)
        self.assertNotIn(threading.current_thread().name, writers)

    def test_session_file_has_perf_clock_and_stops_cleanly(self):
        """Verifies artus.log gets the messages of its session with a perf_counter_ns column."""
        with tempfile.TemporaryDirectory() as tmp:
            self.logger.info("before session")
            before = time.perf_counter_ns()
            path = start_session_log(self.logger, tmp)
            self.assertEqual(path, Path(tmp) / "artus.log")
            self.logger.warning("in session")
            after = time.perf_counter_ns()
            stop_session_log(self.logger, path)
            self.logger.info("after session")
            flush_logger(self.logger)
            lines = path.read_text().splitlines()

        self.assertEqual(len(lines), 1)
        self.assertTrue(lines[0].endswith("WARNING in session"))
        self.assertTrue(before <= int(lines[0].split()[0]) <= after)
        self.assertIn("after session", self.console.getvalue())

    def test_direct_output_by_default_keeps_order_with_prints(self):
        """Verifies default output is written inside the log call, in order with other writes."""
        setup_logger(self.name, logging.INFO, "%(message)s")  # threaded=False
        self.assertNotIsInstance(self.logger.handlers[0], logging.handlers.QueueHandler)
        self.console.write("prompt 1\n")
        self.logger.info("log A")
        self.console.write("prompt 2\n")
        self.logger.info("log B")
        self.assertEqual(
            self.console.getvalue(), "prompt 1\nINFO log A\nprompt 2\nINFO log B\n"
        )

    def test_session_turns_threading_on_and_back_off(self):
        """Verifies a timing session uses the thread and direct output returns after it."""
        setup_logger(self.name, logging.INFO, "%(message)s")
        output = log_setup._outputs[self.name]
        self.assertFalse(output.threaded)
        with tempfile.TemporaryDirectory() as tmp:
            path = start_session_log(self.logger, tmp)
            self.assertTrue(output.threaded)
            self.logger.info("recorded")
            stop_session_log(self.logger, path)
            self.assertFalse(output.threaded)
            self.assertIn("INFO recorded", path.read_text())
        self.assertEqual(self.logger.handlers, [output.console])

    def test_application_logger_is_left_alone(self):
        """Verifies a logger with its own handlers gets no queue and no session file."""
        own = logging.getLogger(f"{self.name}-own")
        handler = logging.NullHandler()
        own.addHandler(handler)
        try:
            setup_logger(own.name, logging.INFO, "%(message)s")
            self.assertEqual(own.handlers, [handler])
            with tempfile.TemporaryDirectory() as tmp:
                self.assertIsNone(start_session_log(own, tmp))
                self.assertEqual(list(Path(tmp).iterdir()), [])
        finally:
            own.removeHandler(handler)


if __name__ == "__main__":
    unittest.main()
