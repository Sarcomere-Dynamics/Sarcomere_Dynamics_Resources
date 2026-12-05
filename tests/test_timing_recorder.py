"""Tests for artusapi.debug.TimingRecorder and its hooks (no hardware)."""

from __future__ import annotations

import itertools
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

from artusapi.common.modbus_map import ModbusMap
from artusapi.common.rate_limiter import WaitResult
from artusapi.communication.communication_handler import (
    CommandType,
    CommunicationHandler,
)
from artusapi.debug import RECORD_FIELDS, TimingRecorder, load_timing_log
from tests.mocks import build_api

REG = ModbusMap().modbus_reg_map


class StepClock:
    """Clock that advances a fixed step on every read."""

    def __init__(self, step_ns: int = 1000):
        self.now = 0
        self.step_ns = step_ns

    def __call__(self) -> int:
        self.now += self.step_ns
        return self.now


class FakeClient:
    """Stands in for ModbusRTU: scripted replies, optional failures."""

    def __init__(self):
        self.last_attempts = 1
        self.read_reply = [1, 2, 3]
        self.fail_with = None

    def open(self):
        pass

    def close(self):
        pass

    def _maybe_fail(self):
        if self.fail_with is not None:
            raise self.fail_with

    def send(self, data, command_type):
        self._maybe_fail()
        return True

    def receive(self, data):
        self._maybe_fail()
        return self.read_reply

    def send_receive(self, read_start, read_count, write_start, values):
        self._maybe_fail()
        return self.read_reply


def make_handler(recorder):
    """Builds a real CommunicationHandler on a FakeClient with *recorder* attached."""
    client = FakeClient()
    with patch(
        "artusapi.communication.communication_handler.ModbusRTU", return_value=client
    ):
        handler = CommunicationHandler(port="MOCK", slave_address=1)
    handler.timing = recorder
    return handler, client


class TestRecorderSteps(unittest.TestCase):
    """The recorder on its own, driven step by step."""

    def test_record_has_every_field_and_ordered_timestamps(self):
        """Verifies a full cycle yields one record with all fields and ordered times."""
        clock = StepClock()
        rec = TimingRecorder(clock=clock)
        rec.begin_cycle()
        rec.note_wait(
            clock(), WaitResult(deadline_ns=clock(), release_ns=clock(), overrun=False)
        )
        rec.begin_transaction(
            "readwrite", write_start=1, write_values=[5], read_start=201, read_count=2
        )
        rec.end_transaction(ok=True, read_values=[7, 8], attempts=1)
        rec.annotate(
            reg_key="feedback_position_start_reg",
            target_field="position",
            targets=[5],
            feedback=[7, 8],
        )
        rec.flush()

        self.assertEqual(len(rec.records), 1)
        r = rec.records[0]
        self.assertEqual(set(r), set(RECORD_FIELDS))
        times = [
            r[k]
            for k in (
                "t_call",
                "t_wait",
                "t_deadline",
                "t_release",
                "t_tx",
                "t_rx",
                "t_done",
            )
        ]
        self.assertEqual(times, sorted(times))
        self.assertEqual(r["rtt_ns"], r["t_rx"] - r["t_tx"])
        self.assertEqual(r["lateness_ns"], r["t_release"] - r["t_deadline"])
        self.assertEqual(r["decode_ns"], r["t_done"] - r["t_rx"])
        self.assertEqual(r["pack_ns"], r["t_wait"] - r["t_call"])
        self.assertEqual(r["cycle_id"], 1)
        self.assertEqual(r["targets"], [5])
        self.assertEqual(r["feedback"], [7, 8])
        self.assertIsNone(r["hand_ts_us"])
        self.assertIsNone(r["hand_fb_seq"])

    def test_period_is_per_stream(self):
        """Verifies period_ns is measured against the previous record of the same stream."""
        clock = StepClock()
        rec = TimingRecorder(clock=clock)
        for _ in range(3):
            rec.begin_transaction("write", write_start=1, write_values=[0])
            rec.end_transaction(ok=True)
            rec.annotate(target_field="position")
            rec.begin_transaction("read", read_start=201, read_count=1)
            rec.end_transaction(ok=True, read_values=[0])
        rec.flush()

        writes = [r for r in rec.records if r["op"] == "write"]
        self.assertIsNone(writes[0]["period_ns"])
        for prev, cur in itertools.pairwise(writes):
            self.assertEqual(cur["period_ns"], cur["t_tx"] - prev["t_tx"])

    def test_fb_repeat(self):
        """Verifies fb_repeat flags a read equal to the previous read of that block."""
        rec = TimingRecorder(clock=StepClock())
        for values in ([1, 2], [1, 2], [1, 3]):
            rec.begin_transaction("read", read_start=201, read_count=2)
            rec.end_transaction(ok=True, read_values=values)
        rec.flush()
        self.assertEqual([r["fb_repeat"] for r in rec.records], [False, True, False])
        self.assertAlmostEqual(rec.summary()["feedback_repeat_ratio"], 1 / 3)

    def test_payloads_can_be_left_out(self):
        """Verifies record_payloads=False drops targets, feedback and raw registers."""
        rec = TimingRecorder(record_payloads=False, clock=StepClock())
        rec.begin_transaction(
            "readwrite", write_start=1, write_values=[5], read_start=201, read_count=1
        )
        rec.end_transaction(ok=True, read_values=[7])
        rec.annotate(targets=[5], feedback=[7], target_field="position")
        rec.flush()
        r = rec.records[0]
        for key in ("targets", "feedback", "write_values", "read_values"):
            self.assertIsNone(r[key])
        self.assertEqual(r["target_field"], "position")
        self.assertIsNotNone(r["rtt_ns"])

    def test_summary_counts(self):
        """Verifies summary() reports rate, retries, failures and overruns."""
        clock = StepClock(step_ns=1_000_000)
        rec = TimingRecorder(clock=clock)
        for i in range(11):
            rec.note_wait(clock(), WaitResult(clock(), clock(), overrun=(i == 4)))
            rec.begin_transaction("write", write_start=1)
            rec.end_transaction(ok=(i != 7), attempts=3 if i == 2 else 1)
        s = rec.summary()
        self.assertEqual(s["transactions"], 11)
        self.assertEqual(s["failures"], 1)
        self.assertEqual(s["retries"], 2)
        self.assertEqual(s["overruns"], 1)
        stream = s["streams"]["write"]
        self.assertEqual(stream["count"], 11)
        # 5 clock reads of 1 ms per loop -> 200 Hz
        self.assertAlmostEqual(stream["achieved_hz"], 200.0)
        self.assertAlmostEqual(stream["period"]["mean_us"], 5000.0)
        self.assertIn("200.0 Hz", rec.format_summary())

    def test_file_round_trip_and_mark(self):
        """Verifies records and events written to disk load back unchanged."""
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "session"
            rec = TimingRecorder(
                output_dir=out,
                meta={"robot_type": "artus_dex"},
                keep_in_memory=True,
                flush_interval_s=0.01,
            )
            rec.mark("episode_start", episode=3)
            for i in range(20):
                rec.begin_transaction("read", read_start=201, read_count=1)
                rec.end_transaction(ok=True, read_values=[i])
            rec.close()
            rec.close()  # second close is a no-op

            meta, records = load_timing_log(out)
            self.assertEqual(meta["robot_type"], "artus_dex")
            self.assertIn("unix_time_ns", meta["clock_anchor"])
            self.assertEqual(set(meta["fields"]), set(RECORD_FIELDS))
            self.assertEqual(records, rec.records)
            self.assertEqual(records[0]["kind"], "event")
            self.assertEqual(records[0]["episode"], 3)
            self.assertEqual([r["seq"] for r in records], list(range(21)))


class TestCommunicationHandlerHooks(unittest.TestCase):
    """The bus-level hook in CommunicationHandler."""

    def test_disabled_makes_no_records_and_passes_through(self):
        """Verifies the handler works untimed when no recorder is attached."""
        handler, _ = make_handler(None)
        self.assertEqual(handler.receive_data(amount_dat=3, start=201), [1, 2, 3])
        self.assertIs(handler.send_data([1, 5], CommandType.TARGET_COMMAND.value), True)

    def test_one_record_per_operation(self):
        """Verifies write, read and readwrite each produce one described record."""
        rec = TimingRecorder()
        handler, _ = make_handler(rec)
        handler.send_data([1, 5, 6], CommandType.TARGET_COMMAND.value)
        handler.receive_data(amount_dat=3, start=REG["feedback_position_start_reg"])
        handler.send_receive_data(REG["feedback_position_start_reg"], 3, 1, [5, 6])
        rec.flush()

        write, read, readwrite = rec.records
        self.assertEqual(
            (write["op"], write["write_start"], write["write_values"]),
            ("write", 1, [5, 6]),
        )
        self.assertTrue(write["ok"])
        self.assertEqual(read["op"], "read")
        self.assertEqual(read["reg_key"], "feedback_position_start_reg")
        self.assertEqual(read["read_values"], [1, 2, 3])
        self.assertEqual(readwrite["op"], "readwrite")
        self.assertEqual(readwrite["write_values"], [5, 6])
        self.assertTrue(readwrite["fb_repeat"])
        self.assertTrue(all(r["attempts"] == 1 for r in rec.records))

    def test_status_register_read_is_recorded(self):
        """Verifies a read of the status register stores its value as status."""
        rec = TimingRecorder()
        handler, client = make_handler(rec)
        client.read_reply = 0x27
        self.assertEqual(handler._check_robot_state(), 0x27)
        rec.flush()
        self.assertEqual(rec.records[0]["status"], 0x27)
        self.assertEqual(rec.records[0]["reg_key"], "feedback_register")

    def test_retries_and_failure_are_recorded(self):
        """Verifies attempts are taken from the client and an exception is logged and re-raised."""
        rec = TimingRecorder()
        handler, client = make_handler(rec)
        client.last_attempts = 3
        handler.receive_data(amount_dat=3, start=201)
        client.fail_with = ConnectionError("no reply")
        with self.assertRaises(ConnectionError):
            handler.receive_data(amount_dat=3, start=201)
        rec.flush()

        ok, failed = rec.records
        self.assertEqual(ok["attempts"], 3)
        self.assertFalse(failed["ok"])
        self.assertIn("no reply", failed["error"])
        self.assertIsNotNone(failed["rtt_ns"])
        self.assertEqual(rec.summary()["failures"], 1)


class TestModbusClientAttempts(unittest.TestCase):
    """ModbusClient reports how many tries a call took."""

    def test_last_attempts_counts_retries(self):
        """Verifies last_attempts is 2 after one failed and one good try."""
        from pymodbus.exceptions import ModbusIOException

        from artusapi.communication.ModbusClient.modbus_client import ModbusClient

        client = ModbusClient(timeout=0.1, logger=None, slave_address=1)
        good = MagicMock()
        good.isError.return_value = False
        good.registers = [4, 5]
        client.client = MagicMock()
        client.client.read_holding_registers.side_effect = [
            ModbusIOException("x"),
            good,
        ]
        client.is_connected = lambda: True
        self.assertEqual(client.receive([201, 2], retry_delay=0), [4, 5])
        self.assertEqual(client.last_attempts, 2)


class TestApiIntegration(unittest.TestCase):
    """ArtusAPI with recording on, down to a fake Modbus client."""

    def _api(self, tmp, **kwargs):
        api, _ = build_api(
            robot_type="artus_dex", hand_type="right", timing_log=tmp, **kwargs
        )
        handler, client = make_handler(api.timing)
        api._communication_handler = handler
        api.awake = True
        return api, client

    def test_off_by_default(self):
        """Verifies no recorder exists unless asked for."""
        api, _ = build_api()
        self.assertIsNone(api.timing)

    def test_set_get_joint_angles_logs_targets_and_feedback(self):
        """Verifies an FC 0x17 cycle is logged with limiter times, targets and feedback."""
        with tempfile.TemporaryDirectory() as tmp:
            api, client = self._api(tmp, communication_frequency=1000)
            joints = list(api._robot_handler.robot.hand_joints)
            count = api._feedback_register_count("feedback_position_start_reg")
            client.read_reply = [0] * count
            for angle in (1, 2, 3):
                api.set_get_joint_angles({joints[0]: {"target_angle": angle}})
            api.get_joint_angles()
            api.timing.mark("done")
            with patch("artusapi.artusapi.signal.signal"):
                api.disconnect()

            sessions = list(Path(tmp).iterdir())
            self.assertEqual(len(sessions), 1)
            meta, records = load_timing_log(sessions[0])

        self.assertEqual(meta["robot_type"], "artus_dex")
        self.assertEqual(meta["joint_names"], joints)
        self.assertEqual(meta["communication_frequency_hz"], 1000)

        cycles = [r for r in records if r.get("op") == "readwrite"]
        self.assertEqual(len(cycles), 3)
        for r in cycles:
            self.assertEqual(r["reg_key"], "feedback_position_start_reg")
            self.assertEqual(r["target_field"], "position")
            self.assertEqual(len(r["targets"]), len(joints))
            self.assertEqual(len(r["feedback"]), len(joints))
            self.assertLessEqual(r["t_call"], r["t_wait"])
            self.assertLessEqual(r["t_deadline"], r["t_release"])
            self.assertLessEqual(r["t_release"], r["t_tx"])
            self.assertLessEqual(r["t_tx"], r["t_rx"])
            self.assertLessEqual(r["t_rx"], r["t_done"])
        self.assertEqual([r["cycle_id"] for r in cycles], [1, 2, 3])
        # the limiter schedules consecutive sends exactly one period (1 ms) apart
        for prev, r in itertools.pairwise(cycles):
            self.assertEqual(r["t_deadline"] - prev["t_deadline"], 1_000_000)
            self.assertEqual(r["period_ns"], r["t_tx"] - prev["t_tx"])

        read = next(r for r in records if r.get("op") == "read")
        # a read takes a send slot too, one period after the last write
        self.assertEqual(read["t_deadline"] - cycles[-1]["t_deadline"], 1_000_000)
        self.assertEqual(len(read["feedback"]), len(joints))
        self.assertEqual(records[-1]["label"], "done")

    def test_set_joint_targets_logs_each_field(self):
        """Verifies set_joint_targets logs one write per target field in one cycle."""
        with tempfile.TemporaryDirectory() as tmp:
            api, _ = self._api(tmp, communication_frequency=1000)
            # position control accepts all three target fields
            joint = next(iter(api._robot_handler.robot.hand_joints))
            api.set_joint_targets(
                {joint: {"target_angle": 4, "target_velocity": 10, "target_force": 1}}
            )
            api.timing.close()
            _, records = load_timing_log(next(Path(tmp).iterdir()))

        self.assertEqual(
            [r["target_field"] for r in records], ["position", "velocity", "effort"]
        )
        self.assertEqual({r["cycle_id"] for r in records}, {1})
        self.assertTrue(all(r["op"] == "write" and r["ok"] for r in records))


if __name__ == "__main__":
    unittest.main()
