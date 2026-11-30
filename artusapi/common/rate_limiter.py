"""Fixed-period rate limiter for the host control loop.

Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023-2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

import time
from collections.abc import Callable
from typing import NamedTuple

NS_PER_S = 1_000_000_000

# time.sleep() is only accurate to roughly a scheduler quantum, so the last
# part of every wait is a busy-wait on the clock instead.
DEFAULT_SPIN_S = 0.0005

# The first, long sleep of a wait stops this far ahead of the deadline.
COARSE_MARGIN_NS = 2_000_000


class WaitResult(NamedTuple):
    """Outcome of one :meth:`RateLimiter.wait` call.

    Attributes:
        deadline_ns: Scheduled release time for this slot.
        release_ns: Time the limiter actually returned.
        overrun: True if the caller arrived a full period or more after the
            deadline, so the schedule was restarted from ``release_ns``. A
            loop that cannot keep up and a pause between commands both show
            up this way.
    """

    deadline_ns: int
    release_ns: int
    overrun: bool


class RateLimiter:
    """Releases callers on a fixed-period schedule.

    The schedule is a chain of absolute deadlines (``deadline += period``),
    not "previous send plus a delay", so the time a transaction takes and
    any late wake-up are absorbed by the next wait instead of adding up.
    """

    def __init__(
        self,
        period_s: float,
        clock: Callable[[], int] = time.perf_counter_ns,
        sleep: Callable[[float], None] = time.sleep,
        spin_s: float = DEFAULT_SPIN_S,
    ):
        """Creates the limiter; the schedule starts at the first call.

        The first ``wait()`` or ``try_acquire()`` is released at once and
        becomes the start of the schedule.

        Args:
            period_s: Time between releases, in seconds.
            clock: Monotonic clock returning integer nanoseconds.
            sleep: Function that sleeps for a number of seconds.
            spin_s: Length of the busy-wait at the end of each wait.
        """
        if period_s <= 0:
            raise ValueError(f"period_s must be positive, got {period_s}")
        self._period_ns = round(period_s * NS_PER_S)
        self._clock = clock
        self._sleep = sleep
        self._spin_ns = round(spin_s * NS_PER_S)
        self._coarse_ns = COARSE_MARGIN_NS
        self._deadline_ns: int | None = None
        self.overruns = 0

    @property
    def period_ns(self) -> int:
        """Time between releases, in nanoseconds."""
        return self._period_ns

    @property
    def deadline_ns(self) -> int | None:
        """Scheduled time of the next release; None before the first call."""
        return self._deadline_ns

    def wait(self) -> WaitResult:
        """Blocks until the next slot, then moves the schedule on one period.

        Returns:
            The slot's deadline, the actual release time and whether the
            schedule had to be restarted.
        """
        now = self._clock()
        if self._deadline_ns is None:
            self._deadline_ns = now
        deadline = self._deadline_ns
        # Two sleeps: a long sleep can wake late by more than the spin window
        # (the CPU has gone into a deep idle state), a short one right after
        # it is far more accurate.
        for margin_ns in (self._coarse_ns, self._spin_ns):
            remaining = deadline - now
            if remaining > margin_ns:
                self._sleep((remaining - margin_ns) / NS_PER_S)
                now = self._clock()
        while now < deadline:
            now = self._clock()

        overrun = self._advance(deadline, now)
        return WaitResult(deadline, now, overrun)

    def try_acquire(self) -> bool:
        """Takes the next slot only if it is already due.

        Returns:
            True if the slot was taken, False if it is too early.
        """
        now = self._clock()
        if self._deadline_ns is None:
            self._deadline_ns = now
        if now < self._deadline_ns:
            return False
        self._advance(self._deadline_ns, now)
        return True

    def reset(self) -> None:
        """Restarts the schedule one period from now.

        For commands sent outside the schedule, so the next scheduled send
        still keeps a full period of distance from them.
        """
        self._deadline_ns = self._clock() + self._period_ns

    def _advance(self, deadline: int, now: int) -> bool:
        """Moves to the next deadline, restarting the schedule if it is late.

        A caller that is more than one period late would otherwise be
        released several times back to back to catch up.

        Returns:
            True if the schedule was restarted.
        """
        next_deadline = deadline + self._period_ns
        if next_deadline <= now:
            self._deadline_ns = now + self._period_ns
            self.overruns += 1
            return True
        self._deadline_ns = next_deadline
        return False
