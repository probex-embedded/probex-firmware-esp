#!/usr/bin/env python3
"""Check the SWD diagnostics client without opening a socket."""
import importlib.util
from pathlib import Path
import unittest

tool = Path(__file__).resolve().parents[1] / "tools/swd_diag.py"
spec = importlib.util.spec_from_file_location("swd_diag", tool)
diag = importlib.util.module_from_spec(spec)
spec.loader.exec_module(diag)


class Probe:
    def __init__(self, profile=16, error=0, short=False):
        self.profile = profile
        self.error = error
        self.short = short
        self.buf = b""
        self.requests = []

    def sendall(self, frame):
        chan, flags, tag, size, op, reserved = diag.HEADER.unpack(frame[:8])
        if (chan, flags, size, reserved) != (0, 0, len(frame)-8, 0):
            raise AssertionError("Expected a control request")
        self.requests.append((op, frame[8:]))
        data = {1: bytes([2])+bytes(12), 11: bytes([1, self.profile]),
                0x72: diag.REPORT.pack(*range(27))}[op]
        status = self.error if op == 0x72 else 0
        if self.short and op == 0x72:
            data = data[:-4]
        self.buf = diag.HEADER.pack(0, 5 if status else 1, tag, len(data), op, status) + data

    def recv(self, size):
        n = min(3, size)
        reply, self.buf = self.buf[:n], self.buf[n:]
        return reply


class Diagnostics(unittest.TestCase):
    def test_snapshot(self):
        for clear in (False, True):
            conn = Probe()
            r = diag.snapshot(conn, clear)
            self.assertEqual(conn.requests[-1], (0x72, b"SWD1" + bytes([clear])))
            self.assertEqual(len(r), 27)
            self.assertEqual([r[k] for k in ("ok", "wait", "fault", "parity", "first_ack", "drw")],
                             [2, 3, 5, 9, 16, 23])

    def test_reject_other_profile_before_clear(self):
        conn = Probe(profile=15)
        with self.assertRaises(ValueError):
            diag.snapshot(conn, True)
        self.assertEqual([op for op, _ in conn.requests], [1, 11])

    def test_invalid_report(self):
        for conn in (Probe(error=1), Probe(short=True)):
            with self.assertRaises(ValueError):
                diag.snapshot(conn)


if __name__ == "__main__":
    unittest.main()
