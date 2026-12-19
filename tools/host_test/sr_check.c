// Host test: load a .sr file with libsigrok (reference) and with our srzip reader, compare the samples, then decode
// with libsigrokdecode (reference) and with our decoders and compare the annotations.
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// usage: sr_check FILE uart RX BAUD BITS PARITY(n/e/o) STOP(1/1.5/2) ORDER(lsb/msb)
//        sr_check FILE i2c SCL SDA
//        sr_check FILE spi CLK MOSI MISO CS MODE BITS ORDER        (use - for an unused pin)
#include <glib.h>
#include <libsigrok/libsigrok.h>
#include <libsigrokdecode/libsigrokdecode.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "decoder.h"
#include "srzip.h"

typedef struct {
    uint64_t ss, es;
    char     tok[32];
    int      row;  // 0 = main / MOSI, 1 = MISO
} ann_t;

typedef struct {
    ann_t* a;
    size_t n, cap;
} ann_list_t;

static void ann_push(ann_list_t* l, uint64_t ss, uint64_t es, const char* tok, int row) {
    if (l->n == l->cap) {
        l->cap = l->cap ? l->cap * 2 : 1024;
        l->a   = realloc(l->a, l->cap * sizeof(ann_t));
    }
    ann_t* a = &l->a[l->n++];
    a->ss    = ss;
    a->es    = es;
    a->row   = row;
    snprintf(a->tok, sizeof(a->tok), "%s", tok);
}

// ---------------------------------------------------------------------------------------------------------------
// libsigrok loading

static GByteArray* s_ref;
static int         s_unitsize;

static void datafeed(const struct sr_dev_inst* sdi, const struct sr_datafeed_packet* p, void* cb) {
    if (p->type != SR_DF_LOGIC) return;
    const struct sr_datafeed_logic* l = p->payload;
    s_unitsize                        = l->unitsize;
    const uint8_t* d                  = l->data;
    for (uint64_t i = 0; i < l->length; i += l->unitsize) g_byte_array_append(s_ref, d + i, 1);
}

static uint64_t load_ref(const char* path) {
    struct sr_context* ctx;
    struct sr_session* sess;
    s_ref = g_byte_array_new();
    if (sr_init(&ctx) != SR_OK || sr_session_load(ctx, path, &sess) != SR_OK) {
        fprintf(stderr, "libsigrok cannot load %s\n", path);
        exit(2);
    }
    uint64_t rate = 0;
    GSList*  devs = NULL;
    sr_session_dev_list(sess, &devs);
    if (devs) {
        struct sr_dev_inst* sdi = devs->data;
        GVariant*           gv  = NULL;
        if (sr_config_get(sr_dev_inst_driver_get(sdi), sdi, NULL, SR_CONF_SAMPLERATE, &gv) == SR_OK) {
            rate = g_variant_get_uint64(gv);
            g_variant_unref(gv);
        }
    }
    g_slist_free(devs);
    sr_session_datafeed_callback_add(sess, datafeed, NULL);
    sr_session_start(sess);
    sr_session_run(sess);
    sr_session_stop(sess);
    sr_session_destroy(sess);
    sr_exit(ctx);
    return rate;
}

// ---------------------------------------------------------------------------------------------------------------
// libsigrokdecode

static const char* s_type;
static ann_list_t  s_sig;

static void ann_cb(struct srd_proto_data* pd, void* cb) {
    struct srd_proto_data_annotation* a     = pd->data;
    char**                            names = g_slist_nth_data(pd->pdo->di->decoder->annotations, a->ann_class);
    const char*                       cls   = names[0];
    char**                            texts = a->ann_text;
    int                               nt    = 0;
    while (texts[nt]) nt++;
    const char* last = texts[nt - 1];
    char        tok[32];
    if (!strcmp(s_type, "uart")) {
        if (!strcmp(cls, "rx-data")) {
            snprintf(tok, sizeof(tok), "%lX", strtoul(texts[0], NULL, 16));
            ann_push(&s_sig, pd->start_sample, pd->end_sample, tok, 0);
        } else if ((!strcmp(cls, "rx-parity-err") || !strcmp(cls, "rx-warnings")) && s_sig.n) {
            ann_t* l = &s_sig.a[s_sig.n - 1];
            strcat(l->tok, !strcmp(cls, "rx-parity-err") ? " PE" : " FE");
        }
    } else if (!strcmp(s_type, "i2c")) {
        const char* t = NULL;
        if (!strcmp(cls, "start")) t = "S";
        else if (!strcmp(cls, "repeat-start")) t = "Sr";
        else if (!strcmp(cls, "stop")) t = "P";
        else if (!strcmp(cls, "ack")) t = "A";
        else if (!strcmp(cls, "nack")) t = "N";
        if (t) {
            ann_push(&s_sig, pd->start_sample, pd->end_sample, t, 0);
        } else if (!strcmp(cls, "address-read") || !strcmp(cls, "address-write")) {
            // sigrok also marks the R/W bit with this class ("Write"/"Read"): skip that one
            if (!strcmp(texts[0], "Write") || !strcmp(texts[0], "Read")) return;
            snprintf(tok, sizeof(tok), "%c:%02lX", cls[8] == 'r' ? 'R' : 'W', strtoul(last, NULL, 16));
            ann_push(&s_sig, pd->start_sample, pd->end_sample, tok, 0);
        } else if (!strcmp(cls, "data-read") || !strcmp(cls, "data-write")) {
            snprintf(tok, sizeof(tok), "%02lX", strtoul(last, NULL, 16));
            ann_push(&s_sig, pd->start_sample, pd->end_sample, tok, 0);
        }
    } else if (!strcmp(s_type, "spi")) {
        if (!strcmp(cls, "mosi-data") || !strcmp(cls, "miso-data")) {
            snprintf(tok, sizeof(tok), "%lX", strtoul(texts[0], NULL, 16));
            ann_push(&s_sig, pd->start_sample, pd->end_sample, tok, cls[1] == 'o' ? 0 : 1);
        }
    }
}

static void opt_int(GHashTable* h, const char* k, int64_t v) {
    g_hash_table_insert(h, g_strdup(k), g_variant_ref_sink(g_variant_new_int64(v)));
}
static void opt_str(GHashTable* h, const char* k, const char* v) {
    g_hash_table_insert(h, g_strdup(k), g_variant_ref_sink(g_variant_new_string(v)));
}
static void opt_dbl(GHashTable* h, const char* k, double v) {
    g_hash_table_insert(h, g_strdup(k), g_variant_ref_sink(g_variant_new_double(v)));
}
static void chan(GHashTable* h, const char* k, const char* v) {
    if (v[0] == '-') return;
    g_hash_table_insert(h, g_strdup(k), g_variant_ref_sink(g_variant_new_int32(atoi(v))));
}

static void run_sigrokdecode(const uint8_t* d, size_t n, uint64_t rate, int argc, char** argv) {
    struct srd_session* sess;
    if (srd_init(NULL) != SRD_OK || srd_decoder_load(s_type) != SRD_OK || srd_session_new(&sess) != SRD_OK) {
        fprintf(stderr, "libsigrokdecode init failed\n");
        exit(2);
    }
    GHashTable* opts  = g_hash_table_new_full(g_str_hash, g_str_equal, g_free, (GDestroyNotify)g_variant_unref);
    GHashTable* chans = g_hash_table_new_full(g_str_hash, g_str_equal, g_free, (GDestroyNotify)g_variant_unref);
    if (!strcmp(s_type, "uart")) {
        opt_int(opts, "baudrate", atoi(argv[1]));
        opt_int(opts, "data_bits", atoi(argv[2]));
        opt_str(opts, "parity", argv[3][0] == 'e' ? "even" : (argv[3][0] == 'o' ? "odd" : "none"));
        opt_dbl(opts, "stop_bits", atof(argv[4]));
        opt_str(opts, "bit_order", !strcmp(argv[5], "msb") ? "msb-first" : "lsb-first");
        chan(chans, "rx", argv[0]);
    } else if (!strcmp(s_type, "i2c")) {
        chan(chans, "scl", argv[0]);
        chan(chans, "sda", argv[1]);
    } else {
        int mode = atoi(argv[4]);
        opt_int(opts, "cpol", mode >> 1);
        opt_int(opts, "cpha", mode & 1);
        opt_int(opts, "wordsize", atoi(argv[5]));
        opt_str(opts, "bitorder", !strcmp(argv[6], "msb") ? "msb-first" : "lsb-first");
        chan(chans, "clk", argv[0]);
        chan(chans, "mosi", argv[1]);
        chan(chans, "miso", argv[2]);
        chan(chans, "cs", argv[3]);
    }
    struct srd_decoder_inst* di = srd_inst_new(sess, s_type, opts);
    if (!di || srd_inst_channel_set_all(di, chans) != SRD_OK) {
        fprintf(stderr, "decoder instance setup failed\n");
        exit(2);
    }
    // metadata goes to the existing decoder instances, so set it after creating them
    srd_session_metadata_set(sess, SRD_CONF_SAMPLERATE, g_variant_new_uint64(rate));
    srd_pd_output_callback_add(sess, SRD_OUTPUT_ANN, ann_cb, NULL);
    srd_session_start(sess);
    // feed in chunks like PulseView does
    for (size_t pos = 0; pos < n; pos += 1 << 20) {
        size_t len = n - pos > (1 << 20) ? (1 << 20) : n - pos;
        if (srd_session_send(sess, pos, pos + len, d + pos, len, 1) != SRD_OK) {
            fprintf(stderr, "srd_session_send failed\n");
            exit(2);
        }
    }
    srd_session_destroy(sess);
    srd_exit();
}

// ---------------------------------------------------------------------------------------------------------------
// Our decoder

static ann_list_t s_ours;

static void run_ours(const uint8_t* d, size_t n, uint32_t rate, int argc, char** argv) {
    dec_config_t cfg;
    if (!strcmp(s_type, "uart")) {
        dec_config_defaults(&cfg, DEC_UART);
        cfg.uart.rx        = atoi(argv[0]);
        cfg.uart.baud      = atoi(argv[1]);
        cfg.uart.data_bits = atoi(argv[2]);
        cfg.uart.parity    = argv[3][0] == 'e' ? DEC_PARITY_EVEN : (argv[3][0] == 'o' ? DEC_PARITY_ODD : DEC_PARITY_NONE);
        cfg.uart.stop_bits = !strcmp(argv[4], "2") ? DEC_STOP_2 : (!strcmp(argv[4], "1.5") ? DEC_STOP_1_5 : DEC_STOP_1);
        cfg.uart.msb_first = !strcmp(argv[5], "msb");
        cfg.uart.fmt       = DEC_FMT_HEX;
    } else if (!strcmp(s_type, "i2c")) {
        dec_config_defaults(&cfg, DEC_I2C);
        cfg.i2c.scl = atoi(argv[0]);
        cfg.i2c.sda = atoi(argv[1]);
        cfg.i2c.fmt = DEC_FMT_HEX;
    } else {
        dec_config_defaults(&cfg, DEC_SPI);
        cfg.spi.clk       = atoi(argv[0]);
        cfg.spi.mosi      = argv[1][0] == '-' ? DEC_PIN_NONE : atoi(argv[1]);
        cfg.spi.miso      = argv[2][0] == '-' ? DEC_PIN_NONE : atoi(argv[2]);
        cfg.spi.cs        = argv[3][0] == '-' ? DEC_PIN_NONE : atoi(argv[3]);
        cfg.spi.cpol      = atoi(argv[4]) >> 1;
        cfg.spi.cpha      = atoi(argv[4]) & 1;
        cfg.spi.word_bits = atoi(argv[5]);
        cfg.spi.msb_first = !strcmp(argv[6], "msb");
        cfg.spi.fmt       = DEC_FMT_HEX;
    }
    const char* reason = NULL;
    if (!dec_config_valid(&cfg, &reason)) {
        fprintf(stderr, "our config invalid: %s\n", reason);
        exit(2);
    }
    dec_result_t res = {0};
    dec_run(&cfg, d, n, rate, &res);
    for (int r = 0; r < res.nrows; r++) {
        int row = 0;
        if (!strcmp(s_type, "spi")) row = !strcmp(res.rows[r].name, "MISO");
        for (size_t i = 0; i < res.rows[r].count; i++) {
            const dec_ann_t* a = &res.rows[r].items[i];
            char             tok[32];
            if (!strcmp(s_type, "i2c") || a->kind == ANN_ERROR) {
                snprintf(tok, sizeof(tok), "%s", a->text);
            } else {
                // normalise hex: strip leading zeros
                char* rest = NULL;
                unsigned long v = strtoul(a->text, &rest, 16);
                snprintf(tok, sizeof(tok), "%lX%s", v, rest ? rest : "");
            }
            if (a->kind == ANN_ERROR) {
                char* rest = NULL;
                unsigned long v = strtoul(a->text, &rest, 16);
                snprintf(tok, sizeof(tok), "%lX%s", v, rest ? rest : "");
            }
            ann_push(&s_ours, a->start, a->end, tok, row);
        }
    }
    dec_result_free(&res);
}

// ---------------------------------------------------------------------------------------------------------------

static int compare_row(int row, double tol) {
    ann_t* a[2] = {NULL, NULL};
    size_t na = 0, nb = 0;
    ann_t* sa   = malloc(s_sig.n * sizeof(ann_t) + 1);
    ann_t* sb   = malloc(s_ours.n * sizeof(ann_t) + 1);
    for (size_t i = 0; i < s_sig.n; i++)
        if (s_sig.a[i].row == row) sa[na++] = s_sig.a[i];
    for (size_t i = 0; i < s_ours.n; i++)
        if (s_ours.a[i].row == row) sb[nb++] = s_ours.a[i];
    (void)a;
    int    errors = 0;
    size_t n      = na < nb ? na : nb;
    for (size_t i = 0; i < n && errors < 10; i++) {
        bool same_tok = !strcmp(sa[i].tok, sb[i].tok);
        bool overlap  = (double)sa[i].ss - tol <= (double)sb[i].es && (double)sb[i].ss <= (double)sa[i].es + tol;
        if (!same_tok || !overlap) {
            printf("  row %d #%zu: sigrok '%s' [%llu..%llu]  ours '%s' [%llu..%llu]\n", row, i, sa[i].tok,
                   (unsigned long long)sa[i].ss, (unsigned long long)sa[i].es, sb[i].tok,
                   (unsigned long long)sb[i].ss, (unsigned long long)sb[i].es);
            errors++;
        }
    }
    if (na != nb) {
        printf("  row %d: count differs: sigrok %zu, ours %zu\n", row, na, nb);
        errors++;
    }
    printf("  row %d: %zu annotations compared\n", row, n);
    free(sa);
    free(sb);
    return errors;
}

int main(int argc, char** argv) {
    if (argc < 4) {
        fprintf(stderr, "usage: %s FILE uart|i2c|spi ARGS...\n", argv[0]);
        return 2;
    }
    const char* path = argv[1];
    s_type           = argv[2];
    printf("%s (%s)\n", path, s_type);

    // 1. Load with libsigrok and with our reader, compare
    uint64_t rate = load_ref(path);
    size_t   cap  = s_ref->len + 16;
    uint8_t* ours = malloc(cap);
    srzip_info_t info;
    srzip_err_t  err = srzip_read(path, ours, cap, &info, NULL, NULL);
    int          errors = 0;
    if (err != SRZIP_OK) {
        printf("  FAIL: srzip_read: %s\n", srzip_strerror(err));
        return 1;
    }
    if (info.n != s_ref->len || info.samplerate != rate || memcmp(ours, s_ref->data, info.n) != 0) {
        printf("  FAIL: reader mismatch: ours n=%zu rate=%u, libsigrok n=%u rate=%llu\n", info.n, info.samplerate,
               s_ref->len, (unsigned long long)rate);
        errors++;
    } else {
        printf("  reader OK: %zu samples at %u Hz (unitsize %d)\n", info.n, info.samplerate, info.unitsize);
    }

    // 2. Write with our writer, read back with libsigrok
    char tmp[512];
    snprintf(tmp, sizeof(tmp), "%s.ours.sr", path);
    srzip_meta_t meta = {.samplerate = info.samplerate, .trigger = -1};
    if (srzip_write(tmp, ours, info.n, &meta, NULL, NULL) != SRZIP_OK) {
        printf("  FAIL: srzip_write\n");
        errors++;
    } else {
        GByteArray* keep = s_ref;
        uint64_t    r2   = load_ref(tmp);
        if (s_ref->len != info.n || r2 != info.samplerate || memcmp(s_ref->data, ours, info.n) != 0) {
            printf("  FAIL: libsigrok reads our file differently (n=%u rate=%llu)\n", s_ref->len,
                   (unsigned long long)r2);
            errors++;
        } else {
            printf("  writer OK: libsigrok reads our file identically\n");
        }
        g_byte_array_free(s_ref, TRUE);
        s_ref = keep;
        remove(tmp);
    }

    // 3. Decode with both and compare
    run_sigrokdecode(ours, info.n, rate, argc - 3, argv + 3);
    run_ours(ours, info.n, info.samplerate, argc - 3, argv + 3);
    double tol = 2;
    if (!strcmp(s_type, "uart")) tol = (double)rate / atoi(argv[4]) + 2;
    else if (s_sig.n) {
        // about one bit: estimate from the longest reference annotation
        uint64_t longest = 0;
        for (size_t i = 0; i < s_sig.n; i++)
            if (s_sig.a[i].es - s_sig.a[i].ss > longest) longest = s_sig.a[i].es - s_sig.a[i].ss;
        tol = longest / 8.0 + 2;
    }
    errors += compare_row(0, tol);
    if (!strcmp(s_type, "spi")) errors += compare_row(1, tol);
    printf("  %s\n", errors ? "FAIL" : "PASS");
    return errors ? 1 : 0;
}
