// Min/max (OR/AND) summary pyramid of a capture, for fast drawing at any zoom level
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "summary.h"
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define SUM_ALLOC(s) heap_caps_malloc((s), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define SUM_FREE(p)  heap_caps_free(p)
#else
#define SUM_ALLOC(s) malloc(s)
#define SUM_FREE(p)  free(p)
#endif

void summary_free(summary_t* s) {
    if (s->l1) SUM_FREE(s->l1);
    if (s->l2) SUM_FREE(s->l2);
    memset(s, 0, sizeof(*s));
}

bool summary_build(summary_t* s, const uint8_t* data, size_t n) {
    summary_free(s);
    s->data = data;
    s->n    = n;
    s->n1   = n >> SUMMARY_L1_SHIFT;
    s->n2   = n >> SUMMARY_L2_SHIFT;
    if (s->n1 == 0) return true;
    s->l1 = SUM_ALLOC(s->n1 * 2);
    s->l2 = s->n2 ? SUM_ALLOC(s->n2 * 2) : NULL;
    if (!s->l1 || (s->n2 && !s->l2)) {
        summary_free(s);
        s->data = data;
        s->n    = n;
        return false;
    }
    for (size_t b = 0; b < s->n1; b++) {
        const uint8_t* p = data + (b << SUMMARY_L1_SHIFT);
        uint64_t       o = 0;
        uint64_t       a = ~0ULL;
        for (int k = 0; k < 64; k += 8) {
            uint64_t w;
            memcpy(&w, p + k, 8);
            o |= w;
            a &= w;
        }
        o                |= o >> 32;
        o                |= o >> 16;
        o                |= o >> 8;
        a                &= a >> 32;
        a                &= a >> 16;
        a                &= a >> 8;
        s->l1[2 * b]      = (uint8_t)o;
        s->l1[2 * b + 1]  = (uint8_t)a;
    }
    const size_t per = 1u << (SUMMARY_L2_SHIFT - SUMMARY_L1_SHIFT);
    for (size_t b = 0; b < s->n2; b++) {
        uint8_t o = 0, a = 0xFF;
        for (size_t k = 0; k < per; k++) {
            o |= s->l1[2 * (b * per + k)];
            a &= s->l1[2 * (b * per + k) + 1];
        }
        s->l2[2 * b]     = o;
        s->l2[2 * b + 1] = a;
    }
    return true;
}

void summary_range(const summary_t* s, size_t a, size_t b, uint8_t* or_out, uint8_t* and_out) {
    uint8_t o = 0, n = 0xFF;
    if (b > s->n) b = s->n;
    size_t         i  = a;
    const uint8_t* d  = s->data;
    const size_t   m1 = (1u << SUMMARY_L1_SHIFT) - 1;
    const size_t   m2 = (1u << SUMMARY_L2_SHIFT) - 1;
    if (s->l1) {
        while (i < b && (i & m1)) {
            o |= d[i];
            n &= d[i];
            i++;
        }
        while (i + m1 + 1 <= b && (i & m2) && (i >> SUMMARY_L1_SHIFT) < s->n1) {
            size_t k  = i >> SUMMARY_L1_SHIFT;
            o        |= s->l1[2 * k];
            n        &= s->l1[2 * k + 1];
            i        += m1 + 1;
        }
        if (s->l2) {
            while (i + m2 + 1 <= b && (i >> SUMMARY_L2_SHIFT) < s->n2) {
                size_t k  = i >> SUMMARY_L2_SHIFT;
                o        |= s->l2[2 * k];
                n        &= s->l2[2 * k + 1];
                i        += m2 + 1;
            }
        }
        while (i + m1 + 1 <= b && (i >> SUMMARY_L1_SHIFT) < s->n1) {
            size_t k  = i >> SUMMARY_L1_SHIFT;
            o        |= s->l1[2 * k];
            n        &= s->l1[2 * k + 1];
            i        += m1 + 1;
        }
    }
    while (i < b) {
        o |= d[i];
        n &= d[i];
        i++;
    }
    *or_out  = o;
    *and_out = n;
}
