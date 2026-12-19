#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2027 Nicolai Electronics
# SPDX-License-Identifier: MIT

"""Generate synthetic sigrok session files (.sr) with UART, I2C and SPI traffic for the host tests.

Files are written the way libsigrok/PulseView write them (deflate-compressed ZIP entries), so they also
exercise the deflate path of our srzip reader. With PV_WRITE set to the pv_write tool, a mixed UART/I2C/SPI session
is also written by libsigrok's own srzip output module (what PulseView uses to save). Prints one test spec per line:
    <file> <decoder> <args...>
which run.sh passes to sr_check.
"""
import os
import random
import subprocess
import sys
import zipfile


class Sig:
    def __init__(self, rate, n, idle=0):
        self.rate = rate
        self.data = bytearray([idle]) * n

    def set(self, ch, a, b, level):
        a = max(0, int(round(a)))
        b = min(len(self.data), int(round(b)))
        m = 1 << ch
        d = self.data
        if level:
            for i in range(a, b):
                d[i] |= m
        else:
            nm = 0xFF ^ m
            for i in range(a, b):
                d[i] &= nm

    def level_from(self, ch, a, level):
        self.set(ch, a, len(self.data), level)


def write_sr(path, sig, names, unitsize=1, chunk=1 << 20):
    md = ["[global]", "sigrok version=0.5.2", "", "[device 1]", "capturefile=logic-1",
          f"total probes={len(names)}", f"samplerate={fmt_rate(sig.rate)}", "total analog=0"]
    md += [f"probe{i + 1}={n}" for i, n in enumerate(names)]
    md += [f"unitsize={unitsize}", ""]
    data = bytes(sig.data)
    if unitsize > 1:
        # widen the samples (upper channels random to check that they are ignored)
        rnd = random.Random(1)
        out = bytearray()
        for b in data:
            out.append(b)
            for _ in range(unitsize - 1):
                out.append(rnd.randrange(256))
        data = bytes(out)
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("version", "2")
        z.writestr("metadata", "\n".join(md))
        for k, pos in enumerate(range(0, len(data), chunk * unitsize), 1):
            z.writestr(f"logic-1-{k}", data[pos:pos + chunk * unitsize])


def fmt_rate(r):
    if r % 1000000 == 0:
        return f"{r // 1000000} MHz"
    if r % 1000 == 0:
        return f"{r // 1000} kHz"
    return f"{r} Hz"


# ---------------------------------------------------------------------------------------------------------------

def uart(sig, ch, t, byte, baud, bits=8, parity="n", stop=1.0, bad_parity=False, bad_stop=False, msb=False):
    bp = sig.rate / baud
    frame = [0]
    vals = [(byte >> i) & 1 for i in range(bits)]
    if msb:
        vals.reverse()
    frame += vals
    if parity != "n":
        p = sum(vals) & 1
        if parity == "o":
            p ^= 1
        if bad_parity:
            p ^= 1
        frame.append(p)
    for k, b in enumerate(frame):
        sig.set(ch, t + k * bp, t + (k + 1) * bp, b)
    s0 = t + len(frame) * bp
    sig.set(ch, s0, s0 + stop * bp, 0 if bad_stop else 1)
    if bad_stop:
        sig.set(ch, s0 + stop * bp, s0 + (stop + 1) * bp, 1)
        return s0 + (stop + 1) * bp
    return s0 + stop * bp


def gen_uart(path, rate, baud, bits, parity, stop, n_bytes, errors=False, msb=False, unitsize=1):
    bp = rate / baud
    frame = 1 + bits + (parity != "n") + stop
    n = int((n_bytes * (frame + 3) + 20) * bp)
    sig = Sig(rate, n, idle=0xFF)
    rnd = random.Random(baud)
    t = 10 * bp
    for i in range(n_bytes):
        b = rnd.randrange(1 << bits)
        bad_p = errors and parity != "n" and i % 17 == 5
        bad_s = errors and i % 23 == 7
        t = uart(sig, 3, t, b, baud, bits, parity, stop, bad_p, bad_s, msb)
        t += rnd.choice([0, 0, 0.5, 1, 2.3]) * bp  # idle gaps, fractional
    names = [f"D{i}" for i in range(8 * unitsize)]
    write_sr(path, sig, names, unitsize)
    par = {"n": "n", "e": "e", "o": "o"}[parity]
    return f"{path} uart 3 {baud} {bits} {par} {stop:g} {'msb' if msb else 'lsb'}"


class I2C:
    def __init__(self, sig, scl, sda, freq):
        self.s, self.scl, self.sda = sig, scl, sda
        self.h = sig.rate / freq / 2
        self.t = 5 * self.h

    def start(self):
        s = self.s
        s.level_from(self.sda, self.t, 1)
        s.level_from(self.scl, self.t, 1)
        self.t += self.h
        s.level_from(self.sda, self.t, 0)
        self.t += self.h / 2
        s.level_from(self.scl, self.t, 0)
        self.t += self.h / 2

    def bit(self, b):
        s = self.s
        s.level_from(self.sda, self.t + self.h / 2, b)
        self.t += self.h
        s.level_from(self.scl, self.t, 1)
        self.t += self.h
        s.level_from(self.scl, self.t, 0)

    def byte(self, v, ack=True):
        for i in range(7, -1, -1):
            self.bit((v >> i) & 1)
        self.bit(0 if ack else 1)

    def stop(self):
        s = self.s
        s.level_from(self.sda, self.t + self.h / 2, 0)
        self.t += self.h
        s.level_from(self.scl, self.t, 1)
        self.t += self.h / 2
        s.level_from(self.sda, self.t, 1)
        self.t += 3 * self.h


def gen_i2c(path, rate, freq, n_xfers):
    sig = Sig(rate, int(rate / freq * (n_xfers * 45 + 20)), idle=0xFF)
    bus = I2C(sig, 5, 4, freq)
    rnd = random.Random(freq)
    for i in range(n_xfers):
        addr = rnd.randrange(0x08, 0x78)
        bus.start()
        bus.byte(addr << 1, ack=(i % 7 != 3))  # some address NACKs
        if i % 7 != 3:
            for _ in range(rnd.randrange(1, 4)):
                bus.byte(rnd.randrange(256))
            if i % 2:
                bus.start()  # repeated start, read
                bus.byte((addr << 1) | 1)
                cnt = rnd.randrange(1, 3)
                for k in range(cnt):
                    bus.byte(rnd.randrange(256), ack=(k < cnt - 1))
        bus.stop()
    names = ["D0", "D1", "D2", "D3", "SDA", "SCL", "D6", "D7"]
    write_sr(path, sig, names)
    return f"{path} i2c 5 4"


def gen_spi(path, rate, freq, mode, bits, n_words, with_cs=True, msb=True):
    cpol, cpha = mode >> 1, mode & 1
    h = rate / freq / 2
    sig = Sig(rate, int((n_words * (bits * 2 + 6) + 40) * h), idle=0)
    clk, mosi, miso, cs = 2, 3, 1, 6
    sig.level_from(clk, 0, cpol)
    sig.level_from(cs, 0, 1)
    rnd = random.Random(mode * 100 + bits)
    t = 8 * h
    word = 0
    while word < n_words:
        burst = min(rnd.randrange(1, 5), n_words - word)
        if with_cs:
            sig.level_from(cs, t, 0)
        t += 2 * h
        for _ in range(burst):
            vo, vi = rnd.randrange(1 << bits), rnd.randrange(1 << bits)
            order = range(bits - 1, -1, -1) if msb else range(bits)
            for k in order:
                bo, bi = (vo >> k) & 1, (vi >> k) & 1
                if cpha == 0:
                    sig.level_from(mosi, t - h / 2, bo)
                    sig.level_from(miso, t - h / 2, bi)
                    sig.level_from(clk, t, 1 - cpol)  # leading edge: sample
                    sig.level_from(clk, t + h, cpol)
                else:
                    sig.level_from(clk, t, 1 - cpol)  # leading edge: shift
                    sig.level_from(mosi, t + h / 4, bo)
                    sig.level_from(miso, t + h / 4, bi)
                    sig.level_from(clk, t + h, cpol)  # trailing edge: sample
                t += 2 * h
            t += rnd.choice([0, 0, 2]) * h
        word += burst
        t += h
        if with_cs:
            sig.level_from(cs, t, 1)
        t += 4 * h
    names = ["D0", "MISO", "CLK", "MOSI", "D4", "D5", "CS", "D7"]
    write_sr(path, sig, names)
    return f"{path} spi {clk} {mosi} {miso} {cs if with_cs else '-'} {mode} {bits} {'msb' if msb else 'lsb'}"


def gen_pulseview(path, nch):
    """Mixed session saved by libsigrok itself: D0 UART 115200 8N1, D1/D2 I2C SCL/SDA, D3-D6 SPI SCK/MOSI/MISO/CS
    (mode 0), D7 10 kHz clock. With nch > 8 the extra channels hold a slow counter that the reader must drop.
    The same files can be loaded on the device to test its deflate path:
        tools/la_remote.py fput tools/host_test/build/testdata/pulseview_8ch.sr /sd/logic/pulseview_8ch.sr"""
    rate, n = 2_000_000, 2_000_000
    sig = Sig(rate, n, idle=0)
    for ch in (0, 1, 2, 6):  # UART, SCL, SDA and CS idle high
        sig.level_from(ch, 0, 1)
    t = 1000
    for _ in range(3):
        for b in b"Hello from PulseView! ":
            t = uart(sig, 0, t, b, 115200)
        t += 20000
    bus = I2C(sig, 1, 2, 100_000)
    bus.t = 400_000
    bus.start(); bus.byte(0x3C << 1); bus.byte(0x00); bus.byte(0xAF); bus.stop()  # noqa: E702
    bus.t += 2000
    bus.start(); bus.byte(0x48 << 1); bus.byte(0x01)  # noqa: E702
    bus.start(); bus.byte((0x48 << 1) | 1); bus.byte(0x12); bus.byte(0x34, ack=False); bus.stop()  # noqa: E702
    h = rate / 250_000 / 2
    t = 800_000
    sig.level_from(6, t, 0)
    t += 4 * h
    for vo, vi in zip([0x9F, 0, 0, 0], [0xFF, 0xEF, 0x40, 0x18]):
        for k in range(7, -1, -1):
            sig.level_from(4, t - h / 2, (vo >> k) & 1)
            sig.level_from(5, t - h / 2, (vi >> k) & 1)
            sig.level_from(3, t, 1)
            sig.level_from(3, t + h, 0)
            t += 2 * h
        t += 2 * h
    sig.level_from(6, t + 2 * h, 1)
    p = rate // 10_000
    for a in range(0, n, p):
        sig.set(7, a + p // 2, a + p, 1)

    unitsize = (nch + 7) // 8
    data = bytes(sig.data)
    if unitsize > 1:
        out = bytearray()
        for i, b in enumerate(data):
            out.append(b)
            out += bytes([(i >> 10) & 0xFF]) * (unitsize - 1)
        data = bytes(out)
    names = ["TX", "SCL", "SDA", "SCK", "MOSI", "MISO", "CS", "CLK"] + [f"X{i}" for i in range(8, nch)]
    with open(path + ".bin", "wb") as f:
        f.write(data)
    subprocess.check_call([os.environ["PV_WRITE"], path, path + ".bin", str(rate), str(unitsize), ",".join(names)])
    os.remove(path + ".bin")
    return [f"{path} uart 0 115200 8 n 1 lsb", f"{path} i2c 1 2", f"{path} spi 3 4 5 6 0 8 msb"]


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "testdata"
    os.makedirs(out, exist_ok=True)
    p = lambda name: os.path.join(out, name)
    specs = [
        gen_uart(p("uart_115200_8n1.sr"), 10_000_000, 115200, 8, "n", 1, 300),
        gen_uart(p("uart_9600_8e2_err.sr"), 1_000_000, 9600, 8, "e", 2, 200, errors=True),
        gen_uart(p("uart_1M_7o1.sr"), 8_000_000, 1_000_000, 7, "o", 1, 300, errors=True),
        gen_uart(p("uart_3M_8n1_80MHz.sr"), 80_000_000, 3_000_000, 8, "n", 1, 400),
        gen_uart(p("uart_57600_9n1_msb.sr"), 2_000_000, 57600, 9, "n", 1, 200, msb=True),
        gen_uart(p("uart_unit2.sr"), 4_000_000, 115200, 8, "n", 1, 100, unitsize=2),
        gen_i2c(p("i2c_100k.sr"), 2_000_000, 100_000, 60),
        gen_i2c(p("i2c_400k.sr"), 10_000_000, 400_000, 60),
        gen_i2c(p("i2c_1M_lowrate.sr"), 5_000_000, 1_000_000, 40),
    ]
    for mode in range(4):
        specs.append(gen_spi(p(f"spi_mode{mode}.sr"), 20_000_000, 1_000_000, mode, 8, 200))
    specs.append(gen_spi(p("spi_12bit_lsb.sr"), 10_000_000, 500_000, 1, 12, 100, msb=False))
    specs.append(gen_spi(p("spi_nocs.sr"), 8_000_000, 1_000_000, 0, 8, 150, with_cs=False))
    if os.environ.get("PV_WRITE"):
        specs += gen_pulseview(p("pulseview_8ch.sr"), 8)
        specs += gen_pulseview(p("pulseview_16ch.sr"), 16)
    for s in specs:
        print(s)


if __name__ == "__main__":
    main()
