// sigrok session file (.sr, "srzip" version 2) writer and reader
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// The writer produces a ZIP archive with stored (uncompressed) entries, as PulseView/libsigrok expects:
//   version   = "2"
//   metadata  = INI with [global] and [device 1] sections
//   logic-1-1, logic-1-2, ... = raw samples, unitsize 1 (bit n = channel n)
// The reader accepts stored and deflate entries and unit sizes 1..4 (the lower 8 channels are kept).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRZIP_NUM_CHANNELS 8
#define SRZIP_CHUNK_SIZE   (4u * 1024u * 1024u)

typedef enum {
    SRZIP_OK = 0,
    SRZIP_ERR_IO,      // file could not be opened/read/written
    SRZIP_ERR_FORMAT,  // not a valid ZIP / sigrok session
    SRZIP_ERR_UNSUPPORTED,
    SRZIP_ERR_TOO_BIG,  // more samples than fit in the buffer (data truncated)
    SRZIP_ERR_NOMEM,
    SRZIP_ERR_CRC,
    SRZIP_ERR_CANCELLED,
} srzip_err_t;

// Progress callback: done/total in bytes. Return false to cancel.
typedef bool (*srzip_progress_cb_t)(uint64_t done, uint64_t total, void* ctx);

typedef struct {
    uint32_t    samplerate;
    const char* channel_names[SRZIP_NUM_CHANNELS];  // NULL -> "D<n>"
    int64_t     trigger;                            // informational only, -1 if none
} srzip_meta_t;

srzip_err_t srzip_write(const char* path, const uint8_t* data, size_t n, const srzip_meta_t* meta,
                        srzip_progress_cb_t progress, void* ctx);

typedef struct {
    uint32_t samplerate;
    size_t   n;      // samples read
    size_t   total;  // samples in the file (n < total if truncated)
    int      num_probes;
    int      unitsize;
    int64_t  trigger;  // from the "tanmatsu" entry, -1 if unknown
    char     channel_names[SRZIP_NUM_CHANNELS][32];
} srzip_info_t;

srzip_err_t srzip_read(const char* path, uint8_t* buf, size_t capacity, srzip_info_t* info,
                       srzip_progress_cb_t progress, void* ctx);

const char* srzip_strerror(srzip_err_t err);

uint32_t srzip_crc32(uint32_t crc, const uint8_t* data, size_t len);

#ifdef __cplusplus
}
#endif
