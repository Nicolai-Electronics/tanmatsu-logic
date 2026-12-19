// UART decoder: asynchronous serial, sampled at the centre of every bit
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include <stdio.h>
#include <string.h>
#include "decoder.h"

int dec_uart_run(const dec_uart_cfg_t* c, const uint8_t* s, size_t n, uint32_t rate, dec_result_t* out) {
    if (c->baud == 0 || rate == 0) return -1;
    const double spb = (double)rate / (double)c->baud;  // samples per bit
    if (spb < 2.0) return -2;                           // not enough samples per bit to decode

    dec_row_init(out, 0, "RX");
    const uint8_t mask      = 1u << c->rx;
    const uint8_t idle_raw  = c->invert ? 0 : mask;  // raw level of the idle line
    const uint8_t busy_raw  = idle_raw ^ mask;
    const int     nbits     = c->data_bits;
    const int     par       = (c->parity != DEC_PARITY_NONE) ? 1 : 0;
    const double  stop_len  = (c->stop_bits == DEC_STOP_1) ? 1.0 : ((c->stop_bits == DEC_STOP_1_5) ? 1.5 : 2.0);
    const double  frame_len = (1 + nbits + par + stop_len) * spb;

#define BIT_AT(idx) (((s[(idx)] & mask) != 0) ^ (c->invert != 0))

    // Start in the idle state
    size_t pos = dec_find_change(s, 0, n, mask, busy_raw);
    while (pos < n) {
        size_t st = dec_find_change(s, pos, n, mask, idle_raw);  // falling edge of the start bit
        if (st >= n) break;
        const double t0 = (double)st;
#define SAMPLE_AT(k) ((size_t)(t0 + ((double)(k) + 0.5) * spb))
        size_t stop_s = SAMPLE_AT(1 + nbits + par);
        if (stop_s >= n) break;  // incomplete frame at the end of the capture

        if (BIT_AT(SAMPLE_AT(0)) != 0) {
            // Glitch: the start bit is not low in its centre. Continue after the line is idle again.
            pos = dec_find_change(s, st, n, mask, busy_raw);
            continue;
        }

        uint32_t value = 0;
        int      ones  = 0;
        for (int k = 0; k < nbits; k++) {
            int b  = BIT_AT(SAMPLE_AT(1 + k));
            ones  += b;
            if (c->msb_first)
                value = (value << 1) | (uint32_t)b;
            else
                value |= (uint32_t)b << k;
        }
        bool perr = false;
        if (par) {
            int pb  = BIT_AT(SAMPLE_AT(1 + nbits));
            ones   += pb;
            perr    = (c->parity == DEC_PARITY_EVEN) ? (ones & 1) : !(ones & 1);
        }
        bool ferr = BIT_AT(stop_s) != 1;
        if (!ferr && c->stop_bits == DEC_STOP_2) {
            size_t s2 = SAMPLE_AT(2 + nbits + par);
            if (s2 < n && BIT_AT(s2) != 1) ferr = true;
        }

        size_t end = (size_t)(t0 + frame_len);
        if (end > n) end = n;

        char text[DEC_TEXT_LEN];
        dec_format_value(text, sizeof(text), value, nbits, (dec_fmt_t)c->fmt);
        if (perr || ferr) {
            size_t l = strlen(text);
            snprintf(text + l, sizeof(text) - l, "%s%s", perr ? " PE" : "", ferr ? " FE" : "");
        }
        if (!dec_add(out, 0, (uint32_t)st, (uint32_t)end, (perr || ferr) ? ANN_ERROR : ANN_DATA, text)) {
            break;  // annotation limit reached
        }

        // Continue searching from the centre of the stop bit; after a framing error wait for idle first
        pos = ferr ? dec_find_change(s, stop_s, n, mask, busy_raw) : stop_s;
#undef SAMPLE_AT
    }
#undef BIT_AT
    return 0;
}
