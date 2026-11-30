"""Tests for artusapi.common.rate_limiter.RateLimiter (fake clock, no real time)."""

from __future__ import annotations

import itertools
import unittest

from artusapi.common.rate_limiter import RateLimiter

MS = 1_000_000


class FakeClock:
    """Clock that only moves when told to, or when the limiter sleeps."""

    def __init__(self, sleep_overshoot_ns: int = 0):
        self.now = 1_000 * MS
        self.sleep_overshoot_ns = sleep_overshoot_ns
        self.sleeps: list[float] = []

    def __call__(self) -> int:
        # Each read costs 1 us, so a busy-wait makes progress.
        self.now += 1_000
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += int(seconds * 1e9) + self.sleep_overshoot_ns

    def advance(self, ns: int) -> None:
        self.now += ns


def make(period_ms: float = 10, **clock_kwargs):
    clock = FakeClock(**clock_kwargs)
    limiter = RateLimiter(period_ms / 1000, clock=clock, sleep=clock.sleep)
    return limiter, clock


class TestRateLimiter(unittest.TestCase):
    """Schedule behaviour of the deadline-based limiter."""

    def test_rejects_non_positive_period(self):
        """Verifies a zero or negative period is refused."""
        with self.assertRaises(ValueError):
            RateLimiter(0)

    def test_first_wait_returns_immediately(self):
        """Verifies the first slot is available at construction."""
        limiter, clock = make()
        result = limiter.wait()
        self.assertEqual(clock.sleeps, [])
        self.assertFalse(result.overrun)

    def test_deadlines_are_one_period_apart_regardless_of_work_time(self):
        """Verifies the schedule ignores how long the caller works between waits."""
        limiter, clock = make(period_ms=10)
        deadlines = []
        for work_ms in (1, 7, 3, 9, 0, 5):
            result = limiter.wait()
            deadlines.append(result.deadline_ns)
            self.assertGreaterEqual(result.release_ns, result.deadline_ns)
            clock.advance(work_ms * MS)
        gaps = {b - a for a, b in itertools.pairwise(deadlines)}
        self.assertEqual(gaps, {10 * MS})

    def test_late_wake_up_does_not_accumulate(self):
        """Verifies a sleep that overshoots delays one release, not the schedule."""
        limiter, _clock = make(period_ms=10, sleep_overshoot_ns=2 * MS)
        first = limiter.wait()
        results = [limiter.wait() for _ in range(50)]
        for i, result in enumerate(results, start=1):
            self.assertEqual(result.deadline_ns, first.deadline_ns + i * 10 * MS)
            self.assertLess(result.release_ns - result.deadline_ns, 3 * MS)
        self.assertEqual(limiter.overruns, 0)

    def test_sleeps_in_two_stages_then_spins(self):
        """Verifies a long wait sleeps to 2 ms before the deadline, then to spin_s before it."""
        limiter, clock = make(period_ms=10)
        limiter.wait()
        limiter.wait()
        coarse, fine = clock.sleeps
        self.assertAlmostEqual(coarse, 0.008, delta=0.0001)
        self.assertAlmostEqual(fine, 0.0015, delta=0.0001)

    def test_short_wait_sleeps_once(self):
        """Verifies a wait shorter than the coarse margin only does the fine sleep."""
        limiter, clock = make(period_ms=1.5)
        limiter.wait()
        limiter.wait()
        self.assertEqual(len(clock.sleeps), 1)
        self.assertAlmostEqual(clock.sleeps[0], 0.001, delta=0.0001)

    def test_overrun_restarts_schedule_without_burst(self):
        """Verifies a caller several periods late gets one release, then normal spacing."""
        limiter, clock = make(period_ms=10)
        limiter.wait()
        clock.advance(35 * MS)
        late = limiter.wait()
        self.assertTrue(late.overrun)
        self.assertEqual(limiter.overruns, 1)
        following = limiter.wait()
        self.assertFalse(following.overrun)
        self.assertGreaterEqual(following.release_ns - late.release_ns, 10 * MS)

    def test_try_acquire(self):
        """Verifies try_acquire refuses early calls and takes a due slot."""
        limiter, clock = make(period_ms=10)
        self.assertTrue(limiter.try_acquire())
        self.assertFalse(limiter.try_acquire())
        clock.advance(4 * MS)
        self.assertFalse(limiter.try_acquire())
        clock.advance(7 * MS)
        self.assertTrue(limiter.try_acquire())
        self.assertFalse(limiter.try_acquire())

    def test_reset_puts_next_slot_one_period_away(self):
        """Verifies reset() makes the next slot a full period from now."""
        limiter, clock = make(period_ms=10)
        clock.advance(100 * MS)
        limiter.reset()
        self.assertFalse(limiter.try_acquire())
        clock.advance(9 * MS)
        self.assertFalse(limiter.try_acquire())
        clock.advance(2 * MS)
        self.assertTrue(limiter.try_acquire())


if __name__ == "__main__":
    unittest.main()
