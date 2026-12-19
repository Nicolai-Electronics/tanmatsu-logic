// Min/max (OR/AND) summary pyramid of a capture, for fast drawing at any zoom level
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SUMMARY_L1_SHIFT 6   // 64 samples per level-1 block
#define SUMMARY_L2_SHIFT 12  // 4096 samples per level-2 block

typedef struct {
    const uint8_t* data;
    size_t         n;
    uint8_t*       l1;  // pairs: [or, and] per 64-sample block
    uint8_t*       l2;  // pairs: [or, and] per 4096-sample block
    size_t         n1, n2;
} summary_t;

// Build the summary (allocates from PSRAM). Returns false if out of memory (drawing then falls back to raw data).
bool summary_build(summary_t* s, const uint8_t* data, size_t n);
void summary_free(summary_t* s);
// OR and AND of all samples in [a, b)
void summary_range(const summary_t* s, size_t a, size_t b, uint8_t* or_out, uint8_t* and_out);
