#!/usr/bin/env python3
"""LED-Achterbahn config download / upload over USB serial.

Wire protocol (line-based, hex):

    ### LED-ACHTERBAHN EXPORT v1     (or IMPORT v1 when sent to device)
    FILE /ledcfg.bin <size>
    <2*size hex digits>
    FILE /settings.bin <size>
    <2*size hex digits>
    ### END

Usage:
    python3 config_tool.py download <port> <outfile>
    python3 config_tool.py upload   <port> <infile>

Dependency: pip install pyserial
"""

import argparse
import sys
import time
from pathlib import Path

try:
    import serial
except ImportError:
    sys.exit("Missing dependency. Install with: pip install pyserial")

BAUD = 115200
HEADER_EXPORT = "### LED-ACHTERBAHN EXPORT v1"
HEADER_IMPORT = "### LED-ACHTERBAHN IMPORT v1"
FOOTER = "### END"


def _readline(ser, deadline):
    buf = bytearray()
    while True:
        if time.monotonic() > deadline:
            return None
        chunk = ser.read(1)
        if not chunk:
            continue
        b = chunk[0]
        if b == 0x0D:
            continue
        if b == 0x0A:
            return buf.decode("utf-8", errors="replace")
        buf.append(b)


def download(port: str, outfile: Path, timeout: float):
    print(
        f"Listening on {port}. Trigger 'EXPORTIEREN' on the Cardputer.",
        file=sys.stderr,
    )
    deadline = time.monotonic() + timeout
    with serial.Serial(port, BAUD, timeout=0.2) as ser:
        while True:
            line = _readline(ser, deadline)
            if line is None:
                sys.exit("Timeout waiting for export header.")
            if line == HEADER_EXPORT:
                break

        lines = [line]
        while True:
            line = _readline(ser, deadline)
            if line is None:
                sys.exit("Timeout during transfer.")
            lines.append(line)
            if line == FOOTER:
                break

    outfile.write_text("\n".join(lines) + "\n")
    file_count = sum(1 for l in lines if l.startswith("FILE "))
    print(
        f"Saved {len(lines)} lines ({file_count} files) to {outfile}",
        file=sys.stderr,
    )


def _validate(lines):
    if not lines or lines[0] not in (HEADER_EXPORT, HEADER_IMPORT):
        sys.exit(f"Input must start with: {HEADER_EXPORT}")
    if lines[-1] != FOOTER:
        sys.exit(f"Input must end with: {FOOTER}")
    i = 1
    while i < len(lines) - 1:
        l = lines[i]
        if not l.startswith("FILE "):
            sys.exit(f"Expected FILE line at index {i}, got: {l!r}")
        try:
            _, path, size_s = l.split(" ", 2)
            size = int(size_s)
        except ValueError:
            sys.exit(f"Malformed FILE line: {l!r}")
        if i + 1 >= len(lines):
            sys.exit("Missing hex line.")
        hex_line = lines[i + 1]
        if len(hex_line) != size * 2:
            sys.exit(
                f"Hex length mismatch for {path}: declared {size} bytes,"
                f" got {len(hex_line)} chars."
            )
        try:
            bytes.fromhex(hex_line)
        except ValueError:
            sys.exit(f"Invalid hex for {path}.")
        i += 2


def upload(port: str, infile: Path):
    text = infile.read_text()
    lines = [l for l in text.splitlines() if l != ""]
    _validate(lines)
    lines[0] = HEADER_IMPORT
    payload = ("\n".join(lines) + "\n").encode("utf-8")

    print(
        f"Open '{port}'. Trigger 'IMPORTIEREN' on the Cardputer,",
        file=sys.stderr,
    )
    print("then press Enter here to send.", file=sys.stderr)
    input()

    with serial.Serial(port, BAUD, timeout=2) as ser:
        # Chunk the write so the on-device String buffer can drain.
        view = memoryview(payload)
        sent = 0
        chunk = 256
        while sent < len(view):
            n = ser.write(view[sent : sent + chunk])
            ser.flush()
            sent += n
            time.sleep(0.01)
        print(f"Sent {sent} bytes.", file=sys.stderr)
        print("Reading device response (5s)...", file=sys.stderr)
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            line = ser.readline().decode("utf-8", errors="replace").rstrip()
            if line:
                print(f"  device> {line}", file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)

    dl = sub.add_parser("download", help="Capture an export from the device")
    dl.add_argument("port")
    dl.add_argument("outfile", type=Path)
    dl.add_argument("--timeout", type=float, default=120.0)

    ul = sub.add_parser("upload", help="Send a config file to the device")
    ul.add_argument("port")
    ul.add_argument("infile", type=Path)

    args = ap.parse_args()
    if args.cmd == "download":
        download(args.port, args.outfile, args.timeout)
    else:
        upload(args.port, args.infile)


if __name__ == "__main__":
    main()
