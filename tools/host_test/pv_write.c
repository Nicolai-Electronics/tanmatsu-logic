// Write raw samples to a .sr session with libsigrok's own srzip output module, the code PulseView uses to save
// files. The host tests use it to check our reader against files written the way PulseView writes them.
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// usage: pv_write OUT.sr RAW.bin SAMPLERATE UNITSIZE NAME,NAME,...
#include <glib.h>
#include <libsigrok/libsigrok.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/time.h>

int main(int argc, char** argv) {
    if (argc < 6) {
        fprintf(stderr, "usage: %s OUT.sr RAW.bin SAMPLERATE UNITSIZE NAME,NAME,...\n", argv[0]);
        return 2;
    }
    const char* path     = argv[1];
    uint64_t    rate     = strtoull(argv[3], NULL, 10);
    int         unitsize = atoi(argv[4]);
    gchar*      raw;
    gsize       len;
    if (!g_file_get_contents(argv[2], &raw, &len, NULL)) {
        fprintf(stderr, "cannot read %s\n", argv[2]);
        return 1;
    }

    struct sr_context* ctx;
    if (sr_init(&ctx) != SR_OK) return 1;
    struct sr_dev_inst* sdi   = sr_dev_inst_user_new("Tanmatsu", "host test", "1");
    gchar**             names = g_strsplit(argv[5], ",", -1);
    for (int i = 0; names[i]; i++) sr_dev_inst_channel_add(sdi, i, SR_CHANNEL_LOGIC, names[i]);

    remove(path);  // the srzip output refuses to overwrite
    const struct sr_output* o = sr_output_new(sr_output_find("srzip"), NULL, sdi, path);
    if (!o) {
        fprintf(stderr, "cannot create %s\n", path);
        return 1;
    }

    GString*                  out = NULL;
    struct sr_datafeed_packet pkt;
    struct sr_datafeed_header hdr = {.feed_version = 1};
    gettimeofday(&hdr.starttime, NULL);
    pkt.type    = SR_DF_HEADER;
    pkt.payload = &hdr;
    sr_output_send(o, &pkt, &out);

    struct sr_config        cfg  = {.key = SR_CONF_SAMPLERATE, .data = g_variant_ref_sink(g_variant_new_uint64(rate))};
    struct sr_datafeed_meta meta = {.config = g_slist_append(NULL, &cfg)};
    pkt.type                     = SR_DF_META;
    pkt.payload                  = &meta;
    sr_output_send(o, &pkt, &out);

    // one packet per 64k samples, like a typical acquisition
    size_t step = 65536 * (size_t)unitsize;
    for (size_t pos = 0; pos < len; pos += step) {
        struct sr_datafeed_logic logic = {.length = MIN(step, len - pos), .unitsize = unitsize, .data = raw + pos};
        pkt.type                       = SR_DF_LOGIC;
        pkt.payload                    = &logic;
        if (sr_output_send(o, &pkt, &out) != SR_OK) {
            fprintf(stderr, "srzip output failed\n");
            return 1;
        }
    }
    pkt.type    = SR_DF_END;
    pkt.payload = NULL;
    sr_output_send(o, &pkt, &out);
    sr_output_free(o);

    g_slist_free(meta.config);
    g_variant_unref(cfg.data);
    g_strfreev(names);
    g_free(raw);
    sr_exit(ctx);
    return 0;
}
