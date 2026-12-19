#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2027 Nicolai Electronics
# SPDX-License-Identifier: MIT

"""Host helper for the Tanmatsu logic analyzer debug console (USB serial JTAG).

Examples:
  tools/la_remote.py monitor 10                 # print device output for 10 seconds
  tools/la_remote.py cmd "gen on" "cap 10000000 1048576" --wait 3
  tools/la_remote.py shot screen.png            # save a screenshot
  tools/la_remote.py keys right right enter     # inject navigation keys
  tools/la_remote.py fget /int/logic/a.sr a.sr  # download a file
  tools/la_remote.py fput b.sr /int/logic/b.sr  # upload a file (e.g. a PulseView session to open on the device)
"""
import argparse
import base64
import sys
import time

import serial

try:
    from PIL import Image
except ImportError:  # screenshots need Pillow
    Image = None


def open_port(port):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.05
    # The USB serial JTAG resets the chip when RTS is asserted while DTR is not. Opening the port asserts
    # both; keep DTR asserted and only drop RTS so that the chip never sees the reset pattern.
    ser.dtr = True
    ser.rts = False
    ser.open()
    return ser


def read_for(ser, seconds, echo=True, until=None):
    end = time.time() + seconds
    buf = b""
    while time.time() < end:
        data = ser.read(4096)
        if data:
            buf += data
            if echo:
                sys.stdout.write(data.decode("utf-8", "replace"))
                sys.stdout.flush()
            if until and until.encode() in buf:
                # drain shortly after the marker
                end = min(end, time.time() + 0.2)
    return buf.decode("utf-8", "replace")


def send(ser, line):
    ser.write((line + "\n").encode())
    ser.flush()


def decode_shot(text):
    lines = text.splitlines()
    start = None
    for i, l in enumerate(lines):
        if l.startswith("=== SHOT"):
            start = i
    if start is None:
        raise RuntimeError("no screenshot in output")
    hdr = lines[start].split()
    w, h, bpp, orient = int(hdr[2]), int(hdr[3]), int(hdr[4]), int(hdr[5])
    b64 = []
    for l in lines[start + 1:]:
        if l.startswith("=== END SHOT"):
            break
        l = l.strip()
        if l and all(c.isalnum() or c in "+/=" for c in l):
            b64.append(l)
    data = base64.b64decode("".join(b64))
    nbytes = bpp // 8
    raw = bytearray()
    i = 0
    while i + nbytes < len(data) + 1 and i < len(data):
        count = data[i] + 1
        px = data[i + 1:i + 1 + nbytes]
        raw += px * count
        i += 1 + nbytes
    expected = w * h * nbytes
    if len(raw) < expected:
        raw += bytes(expected - len(raw))
    return w, h, bpp, orient, bytes(raw[:expected])


def save_shot(text, path):
    w, h, bpp, orient, raw = decode_shot(text)
    if bpp == 24:
        img = Image.frombytes("RGB", (w, h), raw, "raw", "BGR")
    elif bpp == 16:
        img = Image.frombytes("RGB", (w, h), raw, "raw", "BGR;16")
    else:
        img = Image.frombytes("RGBA", (w, h), raw, "raw", "BGRA")
    # pax orientation: 1 = rotate CCW, 2 = half, 3 = rotate CW
    if orient == 1:
        img = img.transpose(Image.Transpose.ROTATE_270)
    elif orient == 2:
        img = img.transpose(Image.Transpose.ROTATE_180)
    elif orient == 3:
        img = img.transpose(Image.Transpose.ROTATE_90)
    img.save(path)
    print(f"saved {path} ({img.width}x{img.height})")


def fetch_file(ser, remote, local):
    import zlib
    ser.reset_input_buffer()
    send(ser, "fget " + remote)
    buf = b""
    end = time.time() + 600
    while time.time() < end:
        data = ser.read(65536)
        if data:
            buf += data
            if b"=== END FILE" in buf and buf.rstrip().endswith(b"==="):
                break
            if b"ERR cannot open" in buf:
                raise RuntimeError(f"device cannot open {remote}")
    text = buf.decode("utf-8", "replace")
    start = text.index("=== FILE")
    stop = text.index("=== END FILE")
    body = text[text.index("\n", start) + 1:stop]
    b64 = "".join(l.strip() for l in body.splitlines()
                  if l.strip() and all(c.isalnum() or c in "+/=" for c in l.strip()))
    data = base64.b64decode(b64)
    size, crc = text[stop:].split()[3:5]
    if len(data) != int(size) or zlib.crc32(data) != int(crc, 16):
        raise RuntimeError(f"transfer error: got {len(data)} bytes crc {zlib.crc32(data):08x}, expected {size} {crc}")
    with open(local, "wb") as f:
        f.write(data)
    print(f"fetched {remote} -> {local} ({len(data)} bytes, crc ok)")


def wait_for(ser, pattern, seconds):
    """Read until a line matching the start of `pattern` appears; return that line."""
    end = time.time() + seconds
    buf = getattr(ser, "pending", b"")  # lines received after the previous match
    while True:
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.decode("utf-8", "replace").strip()
            if line.startswith(pattern):
                ser.pending = buf
                return line
            if line.startswith("ERR"):
                raise RuntimeError(line)
        if time.time() >= end:
            raise RuntimeError(f"timeout waiting for {pattern!r}")
        buf += ser.read(max(1, ser.in_waiting))  # return as soon as anything arrives


def put_file(ser, local, remote, chunk=512):
    import zlib
    with open(local, "rb") as f:
        data = f.read()
    ser.reset_input_buffer()
    ser.pending = b""
    send(ser, f"fput {remote} {len(data)}")
    wait_for(ser, "READY", 5)
    t0 = time.time()
    for pos in range(0, len(data), chunk):
        ser.write(data[pos:pos + chunk])
        ser.flush()
        ack = int(wait_for(ser, "ACK ", 10).split()[1])
        if ack != min(pos + chunk, len(data)):
            raise RuntimeError(f"device acknowledged {ack} bytes, expected {pos + chunk}")
    size, crc = wait_for(ser, "=== PUT", 10).split()[2:4]
    if int(size) != len(data) or int(crc, 16) != zlib.crc32(data):
        raise RuntimeError(f"transfer error: device got {size} bytes crc {crc}, sent {len(data)} {zlib.crc32(data):08x}")
    dt = time.time() - t0
    print(f"sent {local} -> {remote} ({len(data)} bytes, crc ok, {len(data) / dt / 1024:.0f} kB/s)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    sub = ap.add_subparsers(dest="mode", required=True)
    m = sub.add_parser("monitor")
    m.add_argument("seconds", type=float, nargs="?", default=10)
    c = sub.add_parser("cmd")
    c.add_argument("commands", nargs="+")
    c.add_argument("--wait", type=float, default=1.0, help="seconds to read after each command")
    s = sub.add_parser("shot")
    s.add_argument("path")
    s.add_argument("--pre", nargs="*", default=[], help="commands to send before the screenshot")
    s.add_argument("--delay", type=float, default=0.5)
    g = sub.add_parser("fget")
    g.add_argument("remote")
    g.add_argument("local")
    p = sub.add_parser("fput")
    p.add_argument("local")
    p.add_argument("remote")
    k = sub.add_parser("keys")
    k.add_argument("keys", nargs="+", help="key names; use name+shift for modifiers, 'type:text' for text")
    k.add_argument("--delay", type=float, default=0.25)
    k.add_argument("--shot", help="save a screenshot afterwards")
    args = ap.parse_args()

    ser = open_port(args.port)
    try:
        if args.mode == "monitor":
            read_for(ser, args.seconds)
        elif args.mode == "cmd":
            for cmd in args.commands:
                send(ser, cmd)
                read_for(ser, args.wait)
        elif args.mode == "fget":
            fetch_file(ser, args.remote, args.local)
        elif args.mode == "fput":
            put_file(ser, args.local, args.remote)
        elif args.mode in ("shot", "keys"):
            if args.mode == "keys":
                for key in args.keys:
                    if key.startswith("type:"):
                        send(ser, "type " + key[5:])
                    else:
                        send(ser, "key " + " ".join(key.split("+")))
                    read_for(ser, args.delay, echo=False)
                path = args.shot
            else:
                for cmd in args.pre:
                    send(ser, cmd)
                    read_for(ser, args.delay, echo=False)
                path = args.path
            if path:
                ser.reset_input_buffer()
                send(ser, "shot")
                out = read_for(ser, 30, echo=False, until="=== END SHOT")
                save_shot(out, path)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
