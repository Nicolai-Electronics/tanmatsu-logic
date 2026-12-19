#!/bin/sh
# Host tests: decoders and .sr reader/writer against libsigrok / libsigrokdecode.
# Needs gcc, pkg-config, libsigrok, libsigrokdecode, glib and zlib development files, and python3.
# SPDX-FileCopyrightText: 2027 Nicolai Electronics
# SPDX-License-Identifier: MIT
set -e
cd "$(dirname "$0")"
OUT=${OUT:-build}
mkdir -p "$OUT"
M=../../main
gcc -O2 -g -Wall -Wno-unused-parameter -I"$M" -o "$OUT/sr_check" sr_check.c "$M/srzip.c" "$M/decoder.c" \
    "$M/dec_uart.c" "$M/dec_i2c.c" "$M/dec_spi.c" \
    $(pkg-config --cflags --libs libsigrok libsigrokdecode glib-2.0 zlib) -lm

# libsigrok's srzip writer, for test files saved the way PulseView saves them
gcc -O2 -g -Wall -o "$OUT/pv_write" pv_write.c $(pkg-config --cflags --libs libsigrok glib-2.0)

PV_WRITE="$OUT/pv_write" python3 gen_signals.py "$OUT/testdata" > "$OUT/specs.txt"
# Extra files given on the command line (e.g. captures fetched from the device): FILE TYPE ARGS...
fail=0
while read -r spec; do
    # shellcheck disable=SC2086
    "$OUT/sr_check" $spec || fail=1
done < "$OUT/specs.txt"
if [ -n "$1" ]; then
    "$OUT/sr_check" "$@" || fail=1
fi
if [ $fail -ne 0 ]; then
    echo "SOME TESTS FAILED"
    exit 1
fi
echo "ALL TESTS PASSED"
