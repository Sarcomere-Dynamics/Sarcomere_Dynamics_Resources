"""Tests for LowLatencySerialClient against a fake Modbus slave on a pseudo-terminal."""

from __future__ import annotations

import os
import sys
import threading
import time
import tty
import unittest

from pymodbus.client import ModbusSerialClient

from artusapi.communication.ModbusRTU.modbus_rtu import LowLatencySerialClient


def crc16(data: bytes) -> bytes:
    """Modbus RTU CRC, low byte first."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return bytes((crc & 0xFF, crc >> 8))


class FakeSlave(threading.Thread):
    """Answers FC 0x03 read requests on the master side of a pty."""

    def __init__(
        self,
        fd: int,
        reply_delay_s: float = 0.0,
        chunks: int = 1,
        chunk_gap_s: float = 0.0,
    ):
        super().__init__(daemon=True)
        self.fd = fd
        self.reply_delay_s = reply_delay_s
        self.chunks = chunks
        self.chunk_gap_s = chunk_gap_s
        self.silent = False

    def run(self):
        buffer = b""
        while True:
            try:
                data = os.read(self.fd, 256)
            except OSError:
                return
            if not data:
                return
            buffer += data
            while len(buffer) >= 8:
                frame, buffer = buffer[:8], buffer[8:]
                if self.silent:
                    continue
                count = int.from_bytes(frame[4:6], "big")
                start = int.from_bytes(frame[2:4], "big")
                payload = b"".join((start + i).to_bytes(2, "big") for i in range(count))
                reply = frame[:2] + bytes([len(payload)]) + payload
                reply += crc16(reply)
                time.sleep(self.reply_delay_s)
                step = -(-len(reply) // self.chunks)
                for i in range(0, len(reply), step):
                    os.write(self.fd, reply[i : i + step])
                    time.sleep(self.chunk_gap_s)


@unittest.skipUnless(sys.platform.startswith("linux"), "needs a Linux pseudo-terminal")
class TestLowLatencySerialClient(unittest.TestCase):
    """Correctness and latency of the blocking-read client."""

    def _open(self, client_cls, **slave_kwargs):
        master, slave = os.openpty()
        tty.setraw(master)
        fake = FakeSlave(master, **slave_kwargs)
        fake.start()
        client = client_cls(
            port=os.ttyname(slave), baudrate=115200, timeout=0.2, retries=0
        )
        self.assertTrue(client.connect())
        self.addCleanup(os.close, slave)
        self.addCleanup(os.close, master)
        self.addCleanup(client.close)
        return client, fake

    def _median_rtt_ms(self, client, n=200):
        times = []
        for _ in range(n):
            start = time.perf_counter()
            result = client.read_holding_registers(201, count=9, device_id=9)
            times.append(time.perf_counter() - start)
            self.assertEqual(result.registers, list(range(201, 210)))
        return sorted(times)[n // 2] * 1000

    def test_reads_whole_reply(self):
        """Verifies a reply delivered in one piece decodes correctly."""
        client, _ = self._open(LowLatencySerialClient)
        result = client.read_holding_registers(500, count=40, device_id=9)
        self.assertEqual(result.registers, list(range(500, 540)))

    def test_reads_reply_arriving_in_pieces(self):
        """Verifies a reply split into delayed chunks is still assembled."""
        client, _ = self._open(LowLatencySerialClient, chunks=4, chunk_gap_s=0.003)
        for _ in range(5):
            result = client.read_holding_registers(500, count=40, device_id=9)
            self.assertEqual(result.registers, list(range(500, 540)))

    def test_no_reply_times_out(self):
        """Verifies a silent slave ends in a Modbus error after the port timeout, not a hang."""
        from pymodbus.exceptions import ModbusIOException

        client, fake = self._open(LowLatencySerialClient)
        fake.silent = True
        start = time.perf_counter()
        with self.assertRaises(ModbusIOException):
            client.read_holding_registers(201, count=9, device_id=9)
        self.assertLess(time.perf_counter() - start, 1.0)

    def test_faster_than_stock_client(self):
        """Verifies the round trip no longer carries the stock client's 2 ms of polling."""
        stock, _ = self._open(ModbusSerialClient, reply_delay_s=0.0005)
        fast, _ = self._open(LowLatencySerialClient, reply_delay_s=0.0005)
        stock_ms = self._median_rtt_ms(stock)
        fast_ms = self._median_rtt_ms(fast)
        print(
            f"\n  median round trip, slave replies after 0.5 ms: stock {stock_ms:.2f} ms, low-latency {fast_ms:.2f} ms"
        )
        self.assertGreater(stock_ms, 2.0)
        self.assertLess(fast_ms, 1.2)


if __name__ == "__main__":
    unittest.main()
