// I2C decoder: START / repeated START / STOP, 7-bit address with R/W, data bytes and ACK/NACK
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include <stdio.h>
#include <string.h>
#include "decoder.h"

int dec_i2c_run(const dec_i2c_cfg_t* c, const uint8_t* s, size_t n, uint32_t rate, dec_result_t* out) {
    dec_row_init(out, 0, "I2C");
    const uint8_t mscl = 1u << c->scl;
    const uint8_t msda = 1u << c->sda;
    const uint8_t mask = mscl | msda;

    // Width used for START/STOP markers until the bit period is known: half a 100 kHz bit
    uint32_t half = rate / 200000;
    if (half < 1) half = 1;

    bool     in_xfer     = false;
    bool     expect_addr = false;
    int      nb          = 0;
    uint32_t byte        = 0;
    size_t   rise[9];

    uint8_t cur = s[0] & mask;
    size_t  i   = 0;
    for (;;) {
        size_t j = dec_find_change(s, i + 1, n, mask, cur);
        if (j >= n) break;
        uint8_t nv      = s[j] & mask;
        bool    scl_old = cur & mscl, scl_new = nv & mscl;
        bool    sda_old = cur & msda, sda_new = nv & msda;

        if (scl_old && scl_new && sda_old != sda_new) {
            // SDA changes while SCL is high: START or STOP condition
            uint32_t end = (uint32_t)(j + half);
            if (!sda_new) {
                if (!dec_add(out, 0, (uint32_t)j, end, ANN_START, in_xfer ? "Sr" : "S")) break;
                in_xfer     = true;
                expect_addr = true;
            } else {
                if (!dec_add(out, 0, (uint32_t)j, end, ANN_STOP, "P")) break;
                in_xfer = false;
            }
            nb   = 0;
            byte = 0;
        } else if (!scl_old && scl_new && in_xfer) {
            // SCL rising edge: sample SDA
            int b    = sda_new ? 1 : 0;
            rise[nb] = j;
            if (nb < 8) byte = (byte << 1) | (uint32_t)b;
            nb++;
            if (nb == 9) {
                uint32_t period = (uint32_t)((rise[8] - rise[0]) / 8);
                if (period < 2) period = 2;
                half                    = period / 2;
                uint32_t       bstart   = (rise[0] > half) ? (uint32_t)(rise[0] - half) : 0;
                uint32_t       ack_from = (uint32_t)(rise[8] - half);
                char           text[DEC_TEXT_LEN];
                dec_ann_kind_t kind;
                if (expect_addr) {
                    snprintf(text, sizeof(text), "%c:%02lX", (byte & 1) ? 'R' : 'W', (unsigned long)(byte >> 1));
                    kind        = ANN_ADDR;
                    expect_addr = false;
                } else {
                    dec_format_value(text, sizeof(text), byte, 8, (dec_fmt_t)c->fmt);
                    kind = ANN_DATA;
                }
                if (!dec_add(out, 0, bstart, ack_from, kind, text)) break;
                if (!dec_add(out, 0, ack_from, (uint32_t)(rise[8] + half), b ? ANN_NACK : ANN_ACK, b ? "N" : "A"))
                    break;
                nb   = 0;
                byte = 0;
            }
        }
        cur = nv;
        i   = j;
    }
    return 0;
}
