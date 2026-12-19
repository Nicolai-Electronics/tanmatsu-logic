// sigrok session file (.sr, "srzip" version 2) writer and reader
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// Plain C (no ESP-IDF dependencies apart from the deflate backend) so it can be tested on the host.
#include "srzip.h"
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "miniz.h"
#define IO_ALLOC(s) heap_caps_aligned_alloc(64, (s), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)
#define IO_FREE(p)  heap_caps_free(p)
#else
#include <zlib.h>
#define IO_ALLOC(s) malloc(s)
#define IO_FREE(p)  free(p)
#endif

#define IO_BUF_SIZE  (32 * 1024)
#define ALIGN_DATA   512  // entry data starts on a sector boundary (fast unaligned-free FAT writes)
#define MAX_ENTRIES  64
#define MAX_NAME     64
#define EXTRA_PAD_ID 0xD935  // same id as Android's zipalign padding

#define SIG_LOCAL   0x04034b50u
#define SIG_CENTRAL 0x02014b50u
#define SIG_EOCD    0x06054b50u

const char* srzip_strerror(srzip_err_t err) {
    switch (err) {
        case SRZIP_OK:
            return "OK";
        case SRZIP_ERR_IO:
            return "I/O error";
        case SRZIP_ERR_FORMAT:
            return "not a sigrok session file";
        case SRZIP_ERR_UNSUPPORTED:
            return "unsupported file contents";
        case SRZIP_ERR_TOO_BIG:
            return "capture too large";
        case SRZIP_ERR_NOMEM:
            return "out of memory";
        case SRZIP_ERR_CRC:
            return "CRC error (file damaged)";
        case SRZIP_ERR_CANCELLED:
            return "cancelled";
    }
    return "unknown error";
}

// ---------------------------------------------------------------------------------------------------------------
// CRC-32 (IEEE 802.3, as used by ZIP), slicing-by-4

static uint32_t crc_table[4][256];
static bool     crc_ready = false;

static void crc_init(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_table[0][i] = c;
    }
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = crc_table[0][i];
        for (int t = 1; t < 4; t++) {
            c               = crc_table[0][c & 0xFF] ^ (c >> 8);
            crc_table[t][i] = c;
        }
    }
    crc_ready = true;
}

uint32_t srzip_crc32(uint32_t crc, const uint8_t* p, size_t len) {
    if (!crc_ready) crc_init();
    crc = ~crc;
    while (len && ((uintptr_t)p & 3)) {
        crc = crc_table[0][(crc ^ *p++) & 0xFF] ^ (crc >> 8);
        len--;
    }
    while (len >= 4) {
        uint32_t w;
        memcpy(&w, p, 4);
        crc ^= w;  // little-endian host/target
        crc  = crc_table[3][crc & 0xFF] ^ crc_table[2][(crc >> 8) & 0xFF] ^ crc_table[1][(crc >> 16) & 0xFF] ^
               crc_table[0][crc >> 24];
        p   += 4;
        len -= 4;
    }
    while (len--) crc = crc_table[0][(crc ^ *p++) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

// ---------------------------------------------------------------------------------------------------------------
// Little-endian helpers

static void put16(uint8_t* p, uint16_t v) {
    p[0] = v;
    p[1] = v >> 8;
}
static void put32(uint8_t* p, uint32_t v) {
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}
static uint16_t get16(const uint8_t* p) {
    return p[0] | (p[1] << 8);
}
static uint32_t get32(const uint8_t* p) {
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

// ---------------------------------------------------------------------------------------------------------------
// Writer

typedef struct {
    char     name[MAX_NAME];
    uint32_t crc, size, offset;
} wentry_t;

typedef struct {
    FILE*               f;
    uint8_t*            buf;  // IO staging buffer
    wentry_t            entries[MAX_ENTRIES];
    int                 nentries;
    uint16_t            dos_time, dos_date;
    uint64_t            done, total;
    srzip_progress_cb_t progress;
    void*               ctx;
} writer_t;

static srzip_err_t write_entry(writer_t* w, const char* name, const uint8_t* data, size_t len) {
    if (w->nentries >= MAX_ENTRIES) return SRZIP_ERR_TOO_BIG;
    wentry_t* e = &w->entries[w->nentries++];
    snprintf(e->name, sizeof(e->name), "%s", name);
    long off = ftell(w->f);
    if (off < 0) return SRZIP_ERR_IO;
    e->offset = (uint32_t)off;
    e->size   = (uint32_t)len;

    // Local header, padded with an extra field so that the data starts on a sector boundary
    size_t   nlen = strlen(e->name);
    size_t   hdr  = 30 + nlen;
    uint32_t pad  = (ALIGN_DATA - ((off + hdr) % ALIGN_DATA)) % ALIGN_DATA;
    if (pad > 0 && pad < 4) pad += ALIGN_DATA;
    uint8_t lh[30];
    put32(lh, SIG_LOCAL);
    put16(lh + 4, 10);  // version needed: 1.0 (stored)
    put16(lh + 6, 0);   // flags
    put16(lh + 8, 0);   // method: stored
    put16(lh + 10, w->dos_time);
    put16(lh + 12, w->dos_date);
    put32(lh + 14, 0);  // crc (patched below)
    put32(lh + 18, (uint32_t)len);
    put32(lh + 22, (uint32_t)len);
    put16(lh + 26, (uint16_t)nlen);
    put16(lh + 28, (uint16_t)pad);
    if (fwrite(lh, 1, 30, w->f) != 30 || fwrite(e->name, 1, nlen, w->f) != nlen) return SRZIP_ERR_IO;
    if (pad) {
        uint8_t extra[ALIGN_DATA + 4] = {0};
        put16(extra, EXTRA_PAD_ID);
        put16(extra + 2, (uint16_t)(pad - 4));
        if (fwrite(extra, 1, pad, w->f) != pad) return SRZIP_ERR_IO;
    }

    // Data (through the staging buffer), CRC computed on the fly
    uint32_t crc = 0;
    size_t   pos = 0;
    while (pos < len) {
        size_t         chunk = len - pos > IO_BUF_SIZE ? IO_BUF_SIZE : len - pos;
        const uint8_t* src   = data + pos;
        if (w->buf) {
            memcpy(w->buf, src, chunk);
            src = w->buf;
        }
        crc = srzip_crc32(crc, src, chunk);
        if (fwrite(src, 1, chunk, w->f) != chunk) return SRZIP_ERR_IO;
        pos     += chunk;
        w->done += chunk;
        if (w->progress && !w->progress(w->done, w->total, w->ctx)) return SRZIP_ERR_CANCELLED;
    }
    e->crc = crc;

    // Patch the CRC into the local header
    long    end = ftell(w->f);
    uint8_t c[4];
    put32(c, crc);
    if (fseek(w->f, off + 14, SEEK_SET) != 0 || fwrite(c, 1, 4, w->f) != 4 || fseek(w->f, end, SEEK_SET) != 0) {
        return SRZIP_ERR_IO;
    }
    return SRZIP_OK;
}

static srzip_err_t write_central(writer_t* w) {
    long cd_off = ftell(w->f);
    if (cd_off < 0) return SRZIP_ERR_IO;
    for (int i = 0; i < w->nentries; i++) {
        wentry_t* e    = &w->entries[i];
        size_t    nlen = strlen(e->name);
        uint8_t   ch[46];
        put32(ch, SIG_CENTRAL);
        put16(ch + 4, 0x0314);  // made by: UNIX, 2.0
        put16(ch + 6, 10);      // version needed
        put16(ch + 8, 0);       // flags
        put16(ch + 10, 0);      // stored
        put16(ch + 12, w->dos_time);
        put16(ch + 14, w->dos_date);
        put32(ch + 16, e->crc);
        put32(ch + 20, e->size);
        put32(ch + 24, e->size);
        put16(ch + 28, (uint16_t)nlen);
        put16(ch + 30, 0);               // extra
        put16(ch + 32, 0);               // comment
        put16(ch + 34, 0);               // disk
        put16(ch + 36, 0);               // internal attributes
        put32(ch + 38, 0100644u << 16);  // external attributes: regular file rw-r--r--
        put32(ch + 42, e->offset);
        if (fwrite(ch, 1, 46, w->f) != 46 || fwrite(e->name, 1, nlen, w->f) != nlen) return SRZIP_ERR_IO;
    }
    long    cd_end = ftell(w->f);
    uint8_t eocd[22];
    put32(eocd, SIG_EOCD);
    put16(eocd + 4, 0);
    put16(eocd + 6, 0);
    put16(eocd + 8, (uint16_t)w->nentries);
    put16(eocd + 10, (uint16_t)w->nentries);
    put32(eocd + 12, (uint32_t)(cd_end - cd_off));
    put32(eocd + 16, (uint32_t)cd_off);
    put16(eocd + 20, 0);
    if (fwrite(eocd, 1, 22, w->f) != 22) return SRZIP_ERR_IO;
    return SRZIP_OK;
}

static void format_samplerate(char* out, size_t len, uint32_t rate) {
    if (rate >= 1000000 && rate % 1000000 == 0) {
        snprintf(out, len, "%lu MHz", (unsigned long)(rate / 1000000));
    } else if (rate >= 1000 && rate % 1000 == 0) {
        snprintf(out, len, "%lu kHz", (unsigned long)(rate / 1000));
    } else {
        snprintf(out, len, "%lu Hz", (unsigned long)rate);
    }
}

srzip_err_t srzip_write(const char* path, const uint8_t* data, size_t n, const srzip_meta_t* meta,
                        srzip_progress_cb_t progress, void* ctx) {
    writer_t* w = calloc(1, sizeof(writer_t));
    if (!w) return SRZIP_ERR_NOMEM;
    w->progress = progress;
    w->ctx      = ctx;
    w->total    = n;
    w->buf      = IO_ALLOC(IO_BUF_SIZE);  // NULL is fine: write directly

    // DOS timestamp (1980-01-01 if the clock is not set)
    time_t    now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    if (tm.tm_year + 1900 < 2020) {
        w->dos_time = 0;
        w->dos_date = (0 << 9) | (1 << 5) | 1;
    } else {
        w->dos_time = (tm.tm_hour << 11) | (tm.tm_min << 5) | (tm.tm_sec / 2);
        w->dos_date = ((tm.tm_year + 1900 - 1980) << 9) | ((tm.tm_mon + 1) << 5) | tm.tm_mday;
    }

    srzip_err_t err = SRZIP_OK;
    w->f            = fopen(path, "wb");
    if (!w->f) {
        err = SRZIP_ERR_IO;
        goto out;
    }

    err = write_entry(w, "version", (const uint8_t*)"2", 1);
    if (err) goto out;

    char rate[24];
    format_samplerate(rate, sizeof(rate), meta->samplerate);
    char   md[1024];
    size_t ml = snprintf(md, sizeof(md),
                         "[global]\nsigrok version=0.5.2\n\n[device 1]\ncapturefile=logic-1\ntotal probes=%d\n"
                         "samplerate=%s\ntotal analog=0\n",
                         SRZIP_NUM_CHANNELS, rate);
    for (int i = 0; i < SRZIP_NUM_CHANNELS; i++) {
        const char* nm = meta->channel_names[i];
        if (nm && nm[0]) {
            ml += snprintf(md + ml, sizeof(md) - ml, "probe%d=%s\n", i + 1, nm);
        } else {
            ml += snprintf(md + ml, sizeof(md) - ml, "probe%d=D%d\n", i + 1, i);
        }
    }
    ml  += snprintf(md + ml, sizeof(md) - ml, "unitsize=1\n");
    err  = write_entry(w, "metadata", (const uint8_t*)md, ml);
    if (err) goto out;

    for (size_t pos = 0, k = 1; pos < n; pos += SRZIP_CHUNK_SIZE, k++) {
        char name[MAX_NAME];
        snprintf(name, sizeof(name), "logic-1-%u", (unsigned)k);
        size_t len = n - pos > SRZIP_CHUNK_SIZE ? SRZIP_CHUNK_SIZE : n - pos;
        err        = write_entry(w, name, data + pos, len);
        if (err) goto out;
    }

    // Extra information for this application (ignored by libsigrok)
    char   extra[64];
    size_t el = snprintf(extra, sizeof(extra), "trigger=%lld\n", (long long)meta->trigger);
    err       = write_entry(w, "tanmatsu", (const uint8_t*)extra, el);
    if (err) goto out;

    err = write_central(w);

out:
    if (w->f) {
        if (fclose(w->f) != 0 && err == SRZIP_OK) err = SRZIP_ERR_IO;
        if (err != SRZIP_OK) remove(path);
    }
    if (w->buf) IO_FREE(w->buf);
    free(w);
    return err;
}

// ---------------------------------------------------------------------------------------------------------------
// Reader

typedef struct {
    char     name[MAX_NAME];
    uint16_t method;
    uint16_t flags;
    uint32_t crc, csize, usize, offset;
} rentry_t;

typedef struct {
    FILE*               f;
    rentry_t*           entries;
    int                 nentries;
    uint8_t*            in;  // input staging buffer
    uint64_t            done, total;
    srzip_progress_cb_t progress;
    void*               ctx;
} reader_t;

// Output sink: converts samples of `unitsize` bytes to 1 byte (lower 8 channels)
typedef struct {
    uint8_t* buf;  // NULL: collect into `mem`
    size_t   cap;
    size_t   n;
    int      unitsize;
    int      phase;  // byte position within the current unit
    uint32_t crc;
    bool     full;
} sink_t;

static void sink_put(sink_t* s, const uint8_t* p, size_t len) {
    s->crc = srzip_crc32(s->crc, p, len);
    if (s->full) return;
    if (s->unitsize == 1) {
        size_t take = len;
        if (s->n + take > s->cap) {
            take    = s->cap - s->n;
            s->full = true;
        }
        memcpy(s->buf + s->n, p, take);
        s->n += take;
        return;
    }
    for (size_t i = 0; i < len; i++) {
        if (s->phase == 0) {
            if (s->n >= s->cap) {
                s->full = true;
                return;
            }
            s->buf[s->n++] = p[i];
        }
        if (++s->phase == s->unitsize) s->phase = 0;
    }
}

static const rentry_t* find_entry(reader_t* r, const char* name) {
    for (int i = 0; i < r->nentries; i++) {
        if (!strcmp(r->entries[i].name, name)) return &r->entries[i];
    }
    return NULL;
}

static srzip_err_t read_central(reader_t* r) {
    if (fseek(r->f, 0, SEEK_END) != 0) return SRZIP_ERR_IO;
    long size = ftell(r->f);
    if (size < 22) return SRZIP_ERR_FORMAT;
    long     tail = size < 65557 ? size : 65557;
    uint8_t* buf  = malloc(tail);
    if (!buf) return SRZIP_ERR_NOMEM;
    if (fseek(r->f, size - tail, SEEK_SET) != 0 || fread(buf, 1, tail, r->f) != (size_t)tail) {
        free(buf);
        return SRZIP_ERR_IO;
    }
    long eocd = -1;
    for (long i = tail - 22; i >= 0; i--) {
        if (get32(buf + i) == SIG_EOCD) {
            eocd = i;
            break;
        }
    }
    if (eocd < 0) {
        free(buf);
        return SRZIP_ERR_FORMAT;
    }
    uint16_t count  = get16(buf + eocd + 10);
    uint32_t cdsize = get32(buf + eocd + 12);
    uint32_t cdoff  = get32(buf + eocd + 16);
    free(buf);
    if (count == 0 || count > 4096 || cdoff + (uint64_t)cdsize > (uint64_t)size) return SRZIP_ERR_FORMAT;

    uint8_t* cd = malloc(cdsize);
    if (!cd) return SRZIP_ERR_NOMEM;
    r->entries = calloc(count, sizeof(rentry_t));
    if (!r->entries) {
        free(cd);
        return SRZIP_ERR_NOMEM;
    }
    if (fseek(r->f, cdoff, SEEK_SET) != 0 || fread(cd, 1, cdsize, r->f) != cdsize) {
        free(cd);
        return SRZIP_ERR_IO;
    }
    size_t p = 0;
    for (int i = 0; i < count; i++) {
        if (p + 46 > cdsize || get32(cd + p) != SIG_CENTRAL) break;
        uint16_t nlen = get16(cd + p + 28);
        uint16_t xlen = get16(cd + p + 30);
        uint16_t clen = get16(cd + p + 32);
        if (p + 46 + nlen > cdsize) break;
        rentry_t* e = &r->entries[r->nentries++];
        e->flags    = get16(cd + p + 8);
        e->method   = get16(cd + p + 10);
        e->crc      = get32(cd + p + 16);
        e->csize    = get32(cd + p + 20);
        e->usize    = get32(cd + p + 24);
        e->offset   = get32(cd + p + 42);
        size_t cp   = nlen < MAX_NAME - 1 ? nlen : MAX_NAME - 1;
        memcpy(e->name, cd + p + 46, cp);
        e->name[cp]  = 0;
        p           += 46 + nlen + xlen + clen;
    }
    free(cd);
    return r->nentries ? SRZIP_OK : SRZIP_ERR_FORMAT;
}

static srzip_err_t seek_data(reader_t* r, const rentry_t* e) {
    uint8_t lh[30];
    if (fseek(r->f, e->offset, SEEK_SET) != 0 || fread(lh, 1, 30, r->f) != 30) return SRZIP_ERR_IO;
    if (get32(lh) != SIG_LOCAL) return SRZIP_ERR_FORMAT;
    long data = (long)e->offset + 30 + get16(lh + 26) + get16(lh + 28);
    if (fseek(r->f, data, SEEK_SET) != 0) return SRZIP_ERR_IO;
    return SRZIP_OK;
}

static bool report(reader_t* r, size_t bytes) {
    r->done += bytes;
    return r->progress ? r->progress(r->done, r->total, r->ctx) : true;
}

static srzip_err_t read_stored(reader_t* r, const rentry_t* e, sink_t* s) {
    size_t left = e->csize;
    while (left) {
        size_t chunk = left > IO_BUF_SIZE ? IO_BUF_SIZE : left;
        if (fread(r->in, 1, chunk, r->f) != chunk) return SRZIP_ERR_IO;
        sink_put(s, r->in, chunk);
        left -= chunk;
        if (!report(r, chunk)) return SRZIP_ERR_CANCELLED;
        if (s->full && s->buf) return SRZIP_OK;  // truncated, no need to read further
    }
    return SRZIP_OK;
}

static srzip_err_t read_deflate(reader_t* r, const rentry_t* e, sink_t* s) {
    srzip_err_t err  = SRZIP_OK;
    size_t      left = e->csize;
#ifdef ESP_PLATFORM
    tinfl_decompressor* d    = malloc(sizeof(tinfl_decompressor));
    uint8_t*            dict = malloc(TINFL_LZ_DICT_SIZE);
    if (!d || !dict) {
        err = SRZIP_ERR_NOMEM;
        goto out;
    }
    tinfl_init(d);
    size_t in_avail = 0, in_pos = 0, dict_ofs = 0;
    for (;;) {
        if (in_avail == 0 && left) {
            size_t chunk = left > IO_BUF_SIZE ? IO_BUF_SIZE : left;
            if (fread(r->in, 1, chunk, r->f) != chunk) {
                err = SRZIP_ERR_IO;
                goto out;
            }
            in_avail  = chunk;
            in_pos    = 0;
            left     -= chunk;
            if (!report(r, chunk)) {
                err = SRZIP_ERR_CANCELLED;
                goto out;
            }
        }
        size_t       in_bytes   = in_avail;
        size_t       out_bytes  = TINFL_LZ_DICT_SIZE - dict_ofs;
        tinfl_status st         = tinfl_decompress(d, r->in + in_pos, &in_bytes, dict, dict + dict_ofs, &out_bytes,
                                                   left ? TINFL_FLAG_HAS_MORE_INPUT : 0);
        in_pos                 += in_bytes;
        in_avail               -= in_bytes;
        if (out_bytes) sink_put(s, dict + dict_ofs, out_bytes);
        dict_ofs = (dict_ofs + out_bytes) & (TINFL_LZ_DICT_SIZE - 1);
        if (st == TINFL_STATUS_DONE) break;
        if (st < 0 || (st == TINFL_STATUS_NEEDS_MORE_INPUT && in_avail == 0 && left == 0)) {
            err = SRZIP_ERR_FORMAT;
            goto out;
        }
        if (s->full && s->buf) break;
    }
out:
    free(d);
    free(dict);
#else
    z_stream zs  = {0};
    uint8_t* out = malloc(IO_BUF_SIZE);
    if (!out || inflateInit2(&zs, -15) != Z_OK) {
        free(out);
        return SRZIP_ERR_NOMEM;
    }
    int zr = Z_OK;
    while (zr != Z_STREAM_END) {
        if (zs.avail_in == 0 && left) {
            size_t chunk = left > IO_BUF_SIZE ? IO_BUF_SIZE : left;
            if (fread(r->in, 1, chunk, r->f) != chunk) {
                err = SRZIP_ERR_IO;
                break;
            }
            zs.next_in   = r->in;
            zs.avail_in  = chunk;
            left        -= chunk;
            if (!report(r, chunk)) {
                err = SRZIP_ERR_CANCELLED;
                break;
            }
        }
        zs.next_out  = out;
        zs.avail_out = IO_BUF_SIZE;
        zr           = inflate(&zs, Z_NO_FLUSH);
        if (zr != Z_OK && zr != Z_STREAM_END) {
            err = SRZIP_ERR_FORMAT;
            break;
        }
        sink_put(s, out, IO_BUF_SIZE - zs.avail_out);
        if (s->full && s->buf) break;
        if (zr == Z_OK && zs.avail_in == 0 && left == 0 && zs.avail_out != 0) {
            err = SRZIP_ERR_FORMAT;  // truncated stream
            break;
        }
    }
    inflateEnd(&zs);
    free(out);
#endif
    return err;
}

static srzip_err_t read_entry(reader_t* r, const rentry_t* e, sink_t* s) {
    if (e->flags & 1) return SRZIP_ERR_UNSUPPORTED;  // encrypted
    srzip_err_t err = seek_data(r, e);
    if (err) return err;
    s->crc = 0;
    if (e->method == 0) {
        err = read_stored(r, e, s);
    } else if (e->method == 8) {
        err = read_deflate(r, e, s);
    } else {
        return SRZIP_ERR_UNSUPPORTED;
    }
    if (err == SRZIP_OK && !s->full && s->crc != e->crc) err = SRZIP_ERR_CRC;
    return err;
}

// Read a small text entry (metadata) into a NUL-terminated malloc'ed string
static srzip_err_t read_text(reader_t* r, const rentry_t* e, char** out) {
    if (e->usize > 64 * 1024) return SRZIP_ERR_UNSUPPORTED;
    char* text = malloc(e->usize + 1);
    if (!text) return SRZIP_ERR_NOMEM;
    sink_t      s   = {.buf = (uint8_t*)text, .cap = e->usize, .unitsize = 1};
    uint64_t    td  = r->done;
    srzip_err_t err = read_entry(r, e, &s);
    r->done         = td;  // metadata does not count for progress
    if (err) {
        free(text);
        return err;
    }
    text[s.n] = 0;
    *out      = text;
    return SRZIP_OK;
}

static char* trim(char* s) {
    while (isspace((unsigned char)*s)) s++;
    char* e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

static uint32_t parse_rate(const char* s) {
    char*  end;
    double v = strtod(s, &end);
    while (*end == ' ') end++;
    switch (*end) {
        case 'k':
        case 'K':
            v *= 1e3;
            break;
        case 'M':
            v *= 1e6;
            break;
        case 'G':
            v *= 1e9;
            break;
        default:
            break;
    }
    return v > 0 && v < 4e9 ? (uint32_t)(v + 0.5) : 0;
}

typedef struct {
    char     capturefile[MAX_NAME];
    int      probes;
    int      unitsize;
    uint32_t rate;
    char     names[SRZIP_NUM_CHANNELS][32];
} meta_t;

static void parse_metadata(char* text, meta_t* m) {
    bool  in_dev = false;
    char* save   = NULL;
    for (char* line = strtok_r(text, "\n", &save); line; line = strtok_r(NULL, "\n", &save)) {
        char* l = trim(line);
        if (l[0] == '[') {
            in_dev = !strncmp(l, "[device 1]", 10);
            continue;
        }
        if (!in_dev) continue;
        char* eq = strchr(l, '=');
        if (!eq) continue;
        *eq       = 0;
        char* key = trim(l);
        char* val = trim(eq + 1);
        if (!strcmp(key, "capturefile")) {
            snprintf(m->capturefile, sizeof(m->capturefile), "%s", val);
        } else if (!strcmp(key, "total probes")) {
            m->probes = atoi(val);
        } else if (!strcmp(key, "unitsize")) {
            m->unitsize = atoi(val);
        } else if (!strcmp(key, "samplerate")) {
            m->rate = parse_rate(val);
        } else if (!strncmp(key, "probe", 5)) {
            int idx = atoi(key + 5);
            if (idx >= 1 && idx <= SRZIP_NUM_CHANNELS) snprintf(m->names[idx - 1], sizeof(m->names[0]), "%s", val);
        }
    }
}

srzip_err_t srzip_read(const char* path, uint8_t* buf, size_t capacity, srzip_info_t* info,
                       srzip_progress_cb_t progress, void* ctx) {
    memset(info, 0, sizeof(*info));
    reader_t    r    = {.progress = progress, .ctx = ctx};
    char*       text = NULL;
    srzip_err_t err  = SRZIP_OK;
    meta_t      m    = {.unitsize = 1, .probes = 8};
    r.f              = fopen(path, "rb");
    if (!r.f) return SRZIP_ERR_IO;
    r.in = IO_ALLOC(IO_BUF_SIZE);
    if (!r.in) r.in = malloc(IO_BUF_SIZE);
    if (!r.in) {
        err = SRZIP_ERR_NOMEM;
        goto out;
    }
    err = read_central(&r);
    if (err) goto out;

    const rentry_t* e = find_entry(&r, "metadata");
    if (!e) {
        err = SRZIP_ERR_FORMAT;
        goto out;
    }
    err = read_text(&r, e, &text);
    if (err) goto out;
    parse_metadata(text, &m);
    free(text);
    text = NULL;
    if (!m.capturefile[0] || m.unitsize < 1 || m.unitsize > 4) {
        err = m.capturefile[0] ? SRZIP_ERR_UNSUPPORTED : SRZIP_ERR_FORMAT;
        goto out;
    }

    // Collect the data entries in order
    const rentry_t* chunks[MAX_ENTRIES];
    int             nchunks = 0;
    e                       = find_entry(&r, m.capturefile);
    if (e) {
        chunks[nchunks++] = e;  // version 1: one file
    } else {
        for (int k = 1; nchunks < MAX_ENTRIES; k++) {
            char name[MAX_NAME + 12];
            snprintf(name, sizeof(name), "%s-%d", m.capturefile, k);
            e = find_entry(&r, name);
            if (!e) break;
            chunks[nchunks++] = e;
        }
    }
    if (nchunks == 0) {
        err = SRZIP_ERR_FORMAT;
        goto out;
    }
    uint64_t total_bytes = 0, comp_bytes = 0;
    for (int i = 0; i < nchunks; i++) {
        total_bytes += chunks[i]->usize;
        comp_bytes  += chunks[i]->csize;
    }
    r.total = comp_bytes;

    sink_t s = {.buf = buf, .cap = capacity, .unitsize = m.unitsize};
    for (int i = 0; i < nchunks; i++) {
        err = read_entry(&r, chunks[i], &s);
        if (err) goto out;
        if (s.full) break;
    }

    info->trigger = -1;
    e             = find_entry(&r, "tanmatsu");
    if (e && read_text(&r, e, &text) == SRZIP_OK) {
        const char* t = strstr(text, "trigger=");
        if (t) info->trigger = strtoll(t + 8, NULL, 10);
        if (info->trigger >= (int64_t)s.n) info->trigger = -1;
        free(text);
        text = NULL;
    }

    info->samplerate = m.rate;
    info->n          = s.n;
    info->total      = total_bytes / m.unitsize;
    info->num_probes = m.probes;
    info->unitsize   = m.unitsize;
    for (int i = 0; i < SRZIP_NUM_CHANNELS; i++) {
        snprintf(info->channel_names[i], sizeof(info->channel_names[i]), "%s", m.names[i]);
    }

out:
    free(text);
    if (r.in) IO_FREE(r.in);
    free(r.entries);
    fclose(r.f);
    return err;
}
