#!/usr/bin/env python3
"""Read C6 SWD diagnostics between debug sessions. No SWD commands are sent."""
import argparse
import json
import socket
import struct

HEADER = struct.Struct("<BBHHBB")
FIELDS = (
    "packets ack0 ok wait ack3 fault ack5 ack6 noack parity request_errors phase_errors sticky "
    "first_kind first_packet first_request first_ack tag hz ap address words span drw ctrl "
    "previous_cycles elapsed_cycles"
).split()
REPORT = struct.Struct("<27I")


def read_exact(conn, length):
    buf = bytearray()
    while len(buf) < length:
        block = conn.recv(length - len(buf))
        if not block:
            raise EOFError("Incomplete ProbeX reply")
        buf.extend(block)
    return buf


def control(conn, tag, op, body):
    conn.sendall(HEADER.pack(0, 0, tag, len(body), op, 0) + body)
    chan, flags, reply_tag, size, opcode, status = HEADER.unpack(read_exact(conn, HEADER.size))
    if (chan, reply_tag, opcode) != (0, tag, op) or size > 4092:
        raise ValueError("Unexpected control reply")
    if status:
        raise ValueError(f"Control {op:#x} returned {status:#x}. Check CONFIG_PROBEX_SWD_DIAGNOSTICS.")
    if flags != 1:
        raise ValueError("Invalid reply flags")
    return read_exact(conn, size)


def snapshot(conn, clear=False):
    hello = control(conn, 1, 1, struct.pack("<BBBH", 2, 2, 0, 4092))
    if len(hello) != 13 or hello[0] != 2:
        raise ValueError("Expected ProbeX V2")
    if control(conn, 2, 11, b"")[:2] != b"\x01\x10":
        raise ValueError("Expected C6 profile 16")
    data = control(conn, 3, 0x72, b"SWD1" + bytes([int(clear)]))
    if len(data) != REPORT.size:
        raise ValueError("Unknown C6 SWD diagnostic format")
    return dict(zip(FIELDS, REPORT.unpack(data)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="C6 IP address or hostname")
    parser.add_argument("--port", type=int, default=7799)
    parser.add_argument("--clear", action="store_true", help="Return the current report and clear it")
    args = parser.parse_args()
    try:
        with socket.create_connection((args.host, args.port), timeout=5) as conn:
            print(json.dumps(snapshot(conn, args.clear), indent=2))
    except (OSError, EOFError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
