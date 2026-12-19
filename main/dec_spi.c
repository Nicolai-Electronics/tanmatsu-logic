// SPI decoder: MOSI/MISO words sampled on the CPOL/CPHA sampling edge, framed by an optional CS
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include <stdio.h>
#include <string.h>
#include "decoder.h"

int dec_spi_run(const dec_spi_cfg_t* c, const uint8_t* s, size_t n, uint32_t rate, dec_result_t* out) {
    (void)rate;
    const uint8_t mclk  = 1u << c->clk;
    const uint8_t mcs   = (c->cs != DEC_PIN_NONE) ? (1u << c->cs) : 0;
    const uint8_t mmosi = (c->mosi != DEC_PIN_NONE) ? (1u << c->mosi) : 0;
    const uint8_t mmiso = (c->miso != DEC_PIN_NONE) ? (1u << c->miso) : 0;
    const uint8_t mask  = mclk | mcs;

    int row_mosi = -1, row_miso = -1, rows = 0;
    if (mmosi) {
        row_mosi = rows++;
        dec_row_init(out, row_mosi, "MOSI");
    }
    if (mmiso) {
        row_miso = rows++;
        dec_row_init(out, row_miso, "MISO");
    }

    // Data is sampled on the rising edge for modes 0 and 3, on the falling edge for modes 1 and 2
    const bool sample_rising = (c->cpol == c->cpha);
    const int  wbits         = c->word_bits;

#define CS_ACTIVE(v) (!mcs || (((v) & mcs) ? (c->cs_active_high != 0) : (c->cs_active_high == 0)))

    int      nb    = 0;
    uint32_t vmosi = 0, vmiso = 0;
    size_t   first = 0, last = 0;
    uint8_t  cur = s[0] & mask;
    size_t   i   = 0;
    for (;;) {
        size_t j = dec_find_change(s, i + 1, n, mask, cur);
        if (j >= n) break;
        uint8_t nv = s[j] & mask;

        if (mcs && ((cur ^ nv) & mcs)) {
            // CS edge: (re)start word alignment, discard a partial word
            nb    = 0;
            vmosi = vmiso = 0;
        }
        if (CS_ACTIVE(nv) && ((cur ^ nv) & mclk)) {
            bool rising = (nv & mclk) != 0;
            if (rising == sample_rising) {
                int bm = (s[j] & mmosi) ? 1 : 0;
                int bs = (s[j] & mmiso) ? 1 : 0;
                if (nb == 0) first = j;
                if (c->msb_first) {
                    vmosi = (vmosi << 1) | (uint32_t)bm;
                    vmiso = (vmiso << 1) | (uint32_t)bs;
                } else {
                    vmosi |= (uint32_t)bm << nb;
                    vmiso |= (uint32_t)bs << nb;
                }
                last = j;
                nb++;
                if (nb == wbits) {
                    size_t   period = (last - first) / (size_t)(wbits - 1);
                    size_t   half   = period / 2;
                    uint32_t start  = (uint32_t)((first > half) ? first - half : 0);
                    uint32_t end    = (uint32_t)(last + (period - half));
                    if (end <= start) end = start + 1;
                    char text[DEC_TEXT_LEN];
                    bool ok = true;
                    if (row_mosi >= 0) {
                        dec_format_value(text, sizeof(text), vmosi, wbits, (dec_fmt_t)c->fmt);
                        ok = dec_add(out, row_mosi, start, end, ANN_DATA, text);
                    }
                    if (ok && row_miso >= 0) {
                        dec_format_value(text, sizeof(text), vmiso, wbits, (dec_fmt_t)c->fmt);
                        ok = dec_add(out, row_miso, start, end, ANN_DATA, text);
                    }
                    if (!ok) break;
                    nb    = 0;
                    vmosi = vmiso = 0;
                }
            }
        }
        cur = nv;
        i   = j;
    }
#undef CS_ACTIVE
    return 0;
}
