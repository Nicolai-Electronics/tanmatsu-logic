// USB serial debug console: key injection, screenshots, capture diagnostics
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// Line based commands on the USB-serial-JTAG port (see tools/la_remote.py):
//   help                       list commands
//   key <name> [shift|ctrl]    inject a navigation key press + release (up, down, left, right, enter, esc, tab,
//                              bksp, f1..f6, pgup, pgdn)
//   type <text>                inject keyboard characters
//   shot                       dump the framebuffer (RLE + base64)
//   fget <path>                dump a file (base64 + CRC)
//   fput <path> <size>         receive a file (raw, acknowledged in 512 byte chunks)
//   ls [dir]                   list a directory
//   stat                       capture status
//   cap <rate> <depth> [trig ch pre]  start a capture directly
//   stop                       stop the capture
//   check                      analyse the capture result (edges, periods, decoder output)
//   gen on [idx] | off         signal generator
//   mem                        heap statistics
#include "console.h"
#include <dirent.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include "bsp/input.h"
#include "capture.h"
#include "decoder.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gfx.h"
#include "la_config.h"
#include "siggen.h"
#include "srzip.h"
#include "status_led.h"

static const char TAG[] = "console";

#define MAX_CMDS 32
#define MAX_ARGS 12

typedef struct {
    const char*      name;
    const char*      help;
    console_cmd_fn_t fn;
} cmd_t;

static cmd_t s_cmds[MAX_CMDS];
static int   s_num_cmds = 0;

void console_add_command(const char* name, const char* help, console_cmd_fn_t fn) {
    if (s_num_cmds < MAX_CMDS) {
        s_cmds[s_num_cmds++] = (cmd_t){name, help, fn};
    }
}

// ----- Key injection -----

typedef struct {
    const char*                name;
    bsp_input_navigation_key_t key;
} key_name_t;

static const key_name_t key_names[] = {
    {"up", BSP_INPUT_NAVIGATION_KEY_UP},          {"down", BSP_INPUT_NAVIGATION_KEY_DOWN},
    {"left", BSP_INPUT_NAVIGATION_KEY_LEFT},      {"right", BSP_INPUT_NAVIGATION_KEY_RIGHT},
    {"enter", BSP_INPUT_NAVIGATION_KEY_RETURN},   {"return", BSP_INPUT_NAVIGATION_KEY_RETURN},
    {"esc", BSP_INPUT_NAVIGATION_KEY_ESC},        {"tab", BSP_INPUT_NAVIGATION_KEY_TAB},
    {"bksp", BSP_INPUT_NAVIGATION_KEY_BACKSPACE}, {"backspace", BSP_INPUT_NAVIGATION_KEY_BACKSPACE},
    {"f1", BSP_INPUT_NAVIGATION_KEY_F1},          {"f2", BSP_INPUT_NAVIGATION_KEY_F2},
    {"f3", BSP_INPUT_NAVIGATION_KEY_F3},          {"f4", BSP_INPUT_NAVIGATION_KEY_F4},
    {"f5", BSP_INPUT_NAVIGATION_KEY_F5},          {"f6", BSP_INPUT_NAVIGATION_KEY_F6},
    {"pgup", BSP_INPUT_NAVIGATION_KEY_PGUP},      {"pgdn", BSP_INPUT_NAVIGATION_KEY_PGDN},
    {"home", BSP_INPUT_NAVIGATION_KEY_HOME},      {"end", BSP_INPUT_NAVIGATION_KEY_END},
};

static void cmd_key(int argc, char** argv) {
    if (argc < 2) {
        printf("usage: key <name> [shift|ctrl|alt|fn]\n");
        return;
    }
    uint32_t mods = 0;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "shift")) mods |= BSP_INPUT_MODIFIER_SHIFT_L;
        if (!strcmp(argv[i], "ctrl")) mods |= BSP_INPUT_MODIFIER_CTRL_L;
        if (!strcmp(argv[i], "alt")) mods |= BSP_INPUT_MODIFIER_ALT_L;
        if (!strcmp(argv[i], "fn")) mods |= BSP_INPUT_MODIFIER_FUNCTION;
    }
    for (size_t i = 0; i < sizeof(key_names) / sizeof(key_names[0]); i++) {
        if (!strcmp(argv[1], key_names[i].name)) {
            bsp_input_event_t ev = {.type = INPUT_EVENT_TYPE_NAVIGATION};
            ev.args_navigation   = (bsp_input_event_args_navigation_t){key_names[i].key, mods, true};
            bsp_input_inject_event(&ev);
            ev.args_navigation.state = false;
            bsp_input_inject_event(&ev);
            printf("OK\n");
            return;
        }
    }
    printf("ERR unknown key\n");
}

static void inject_char(char c) {
    bsp_input_event_t ev       = {.type = INPUT_EVENT_TYPE_KEYBOARD};
    ev.args_keyboard.ascii     = c;
    ev.args_keyboard.utf8[0]   = c;
    ev.args_keyboard.utf8[1]   = '\0';
    ev.args_keyboard.modifiers = 0;
    bsp_input_inject_event(&ev);
}

static void cmd_type(int argc, char** argv) {
    for (int i = 1; i < argc; i++) {
        if (i > 1) inject_char(' ');
        for (const char* p = argv[i]; *p; p++) inject_char(*p);
    }
    printf("OK\n");
}

// ----- Screenshot -----

static const char b64chars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

typedef struct {
    uint8_t in[3];
    int     nin;
    char    line[80];
    int     nline;
    size_t  total;
} b64_t;

static void b64_flush_line(b64_t* b) {
    if (b->nline) {
        b->line[b->nline++] = '\n';
        fwrite(b->line, 1, b->nline, stdout);
        b->nline = 0;
    }
}

static void b64_emit(b64_t* b, int pad) {
    uint32_t v          = (b->in[0] << 16) | (b->in[1] << 8) | b->in[2];
    b->line[b->nline++] = b64chars[(v >> 18) & 63];
    b->line[b->nline++] = b64chars[(v >> 12) & 63];
    b->line[b->nline++] = pad >= 2 ? '=' : b64chars[(v >> 6) & 63];
    b->line[b->nline++] = pad >= 1 ? '=' : b64chars[v & 63];
    if (b->nline >= 76) b64_flush_line(b);
}

static void b64_put(b64_t* b, uint8_t c) {
    b->in[b->nin++] = c;
    b->total++;
    if (b->nin == 3) {
        b64_emit(b, 0);
        b->nin = 0;
    }
}

static void b64_end(b64_t* b) {
    if (b->nin) {
        int pad = 3 - b->nin;
        while (b->nin < 3) b->in[b->nin++] = 0;
        b64_emit(b, pad);
        b->nin = 0;
    }
    b64_flush_line(b);
}

static void cmd_shot(int argc, char** argv) {
    gfx_lock();
    pax_buf_t*     fb    = gfx_fb();
    const uint8_t* px    = pax_buf_get_pixels(fb);
    int            w     = pax_buf_get_width_raw(fb);
    int            h     = pax_buf_get_height_raw(fb);
    int            bpp   = pax_buf_type_info(pax_buf_get_type(fb)).bpp;
    int            bytes = bpp / 8;
    size_t         npx   = (size_t)w * h;
    printf("=== SHOT %d %d %d %d ===\n", w, h, bpp, (int)pax_buf_get_orientation(fb));
    // RLE: [count-1][pixel bytes]
    b64_t  b = {0};
    size_t i = 0;
    while (i < npx) {
        const uint8_t* p   = px + i * bytes;
        size_t         run = 1;
        while (i + run < npx && run < 256 && !memcmp(p, px + (i + run) * bytes, bytes)) run++;
        b64_put(&b, (uint8_t)(run - 1));
        for (int k = 0; k < bytes; k++) b64_put(&b, p[k]);
        i += run;
    }
    b64_end(&b);
    gfx_unlock();
    printf("=== END SHOT %u ===\n", (unsigned)b.total);
    fflush(stdout);
}

// ----- File transfer -----

// fget <path>: dump a file as base64 between markers (with its size and CRC-32)
static void cmd_fget(int argc, char** argv) {
    if (argc < 2) {
        printf("usage: fget <path>\n");
        return;
    }
    FILE* f = fopen(argv[1], "rb");
    if (!f) {
        printf("ERR cannot open %s\n", argv[1]);
        return;
    }
    uint8_t* buf = malloc(4096);
    if (!buf) {
        fclose(f);
        printf("ERR no memory\n");
        return;
    }
    printf("=== FILE %s ===\n", argv[1]);
    b64_t    b   = {0};
    uint32_t crc = 0;
    size_t   n;
    while ((n = fread(buf, 1, 4096, f)) > 0) {
        crc = srzip_crc32(crc, buf, n);
        for (size_t i = 0; i < n; i++) b64_put(&b, buf[i]);
    }
    b64_end(&b);
    printf("=== END FILE %u %08lx ===\n", (unsigned)b.total, (unsigned long)crc);
    fflush(stdout);
    free(buf);
    fclose(f);
}

// fput <path> <size>: receive a file as raw bytes. The driver drops input when its receive buffer is full, so the
// host sends FPUT_CHUNK bytes at a time and waits for "ACK <total>" before sending more.
#define FPUT_CHUNK 512

static void cmd_fput(int argc, char** argv) {
    if (argc < 3) {
        printf("usage: fput <path> <size>\n");
        return;
    }
    size_t size = strtoul(argv[2], NULL, 10);
    FILE*  f    = fopen(argv[1], "wb");
    char*  dir  = strrchr(argv[1], '/');
    if (!f && dir && dir != argv[1]) {
        // create the parent directory (e.g. /int/logic before the first save)
        *dir = '\0';
        mkdir(argv[1], 0775);
        *dir = '/';
        f    = fopen(argv[1], "wb");
    }
    if (!f) {
        printf("ERR cannot create %s\n", argv[1]);
        return;
    }
    uint8_t* buf = malloc(FPUT_CHUNK);
    if (!buf) {
        fclose(f);
        remove(argv[1]);
        printf("ERR no memory\n");
        return;
    }
    printf("READY\n");
    fflush(stdout);
    size_t   done = 0;
    uint32_t crc  = 0;
    bool     ok   = true;
    while (ok && done < size) {
        size_t want = size - done < FPUT_CHUNK ? size - done : FPUT_CHUNK;
        size_t got  = 0;
        while (got < want) {
            int n = usb_serial_jtag_read_bytes(buf + got, want - got, pdMS_TO_TICKS(5000));
            if (n <= 0) {
                ok = false;  // host stopped sending
                break;
            }
            got += n;
        }
        if (ok && fwrite(buf, 1, want, f) != want) ok = false;
        if (ok) {
            crc   = srzip_crc32(crc, buf, want);
            done += want;
            printf("ACK %u\n", (unsigned)done);
            fflush(stdout);
        }
    }
    free(buf);
    if (fclose(f) != 0) ok = false;
    if (!ok) {
        remove(argv[1]);
        printf("ERR transfer failed after %u bytes\n", (unsigned)done);
        return;
    }
    printf("=== PUT %u %08lx ===\n", (unsigned)done, (unsigned long)crc);
}

// ls <dir>
static void cmd_ls(int argc, char** argv) {
    const char* path = argc > 1 ? argv[1] : "/sd/logic";
    DIR*        d    = opendir(path);
    if (!d) {
        printf("ERR cannot open %s\n", path);
        return;
    }
    struct dirent* e;
    while ((e = readdir(d)) != NULL) {
        char        full[300];
        struct stat st;
        snprintf(full, sizeof(full), "%s/%s", path, e->d_name);
        if (stat(full, &st) == 0)
            printf("%10ld %s\n", (long)st.st_size, e->d_name);
        else
            printf("         ? %s\n", e->d_name);
    }
    closedir(d);
}

// uilock on|off: hold the display lock so the UI cannot draw (for PSRAM bandwidth experiments)
static void cmd_uilock(int argc, char** argv) {
    static bool locked = false;
    bool        want   = argc > 1 && !strcmp(argv[1], "on");
    if (want && !locked) gfx_lock();
    if (!want && locked) gfx_unlock();
    locked = want;
    printf("OK ui %s\n", locked ? "locked" : "unlocked");
}

// uiset <rate_idx> <depth_idx> <trig_type> <trig_ch> <pretrig_idx>: capture settings for the UI (not saved, debug)
static void cmd_uiset(int argc, char** argv) {
    if (argc >= 6) {
        g_settings.rate_idx    = atoi(argv[1]);
        g_settings.depth_idx   = atoi(argv[2]);
        g_settings.trig_type   = atoi(argv[3]);
        g_settings.trig_ch     = atoi(argv[4]);
        g_settings.pretrig_idx = atoi(argv[5]);
    }
    printf("OK uiset %d %d %d %d %d\n", g_settings.rate_idx, g_settings.depth_idx, g_settings.trig_type,
           g_settings.trig_ch, g_settings.pretrig_idx);
}

// ----- Capture diagnostics -----

static const char* state_names[] = {"IDLE", "STARTING", "PRETRIG", "ARMED", "CAPTURING", "STOPPING", "DONE", "ERROR"};

static void cmd_stat(int argc, char** argv) {
    capture_status_t st;
    capture_get_status(&st);
    printf("state=%s total=%" PRIu64 " needed=%" PRIu64 " ring=%" PRIu32 " anomalies=%" PRIu32
           " levels=0x%02X rate=%" PRIu32 " err=%s elapsed=%lldus\n",
           state_names[st.state], st.total, st.needed, st.ring_size, st.anomalies, st.levels, st.rate_hz,
           esp_err_to_name(st.error), (long long)st.elapsed_us);
    const capture_result_t* r = capture_get_result();
    printf("result valid=%d n=%u rate=%" PRIu32 " trigger=%lld anomalies=%" PRIu32 " loaded=%d\n", r->valid,
           (unsigned)r->n, r->rate_hz, (long long)r->trigger, r->anomalies, r->loaded);
    printf("led_a=0x%06" PRIX32 "\n", status_led_a_color());
}

static void cmd_cap(int argc, char** argv) {
    if (argc < 3) {
        printf("usage: cap <rate_hz> <depth> [trig(0-5) ch pre%%]\n");
        return;
    }
    capture_params_t p = {
        .rate_hz         = strtoul(argv[1], NULL, 0),
        .clk             = LA_CLK_PLL160,
        .depth           = strtoul(argv[2], NULL, 0),
        .trig_type       = argc > 3 ? atoi(argv[3]) : LA_TRIG_NONE,
        .trig_ch         = argc > 4 ? atoi(argv[4]) : 0,
        .pretrig_percent = argc > 5 ? atoi(argv[5]) : 10,
        .bias            = (la_bias_t)g_settings.bias,
    };
    if (p.rate_hz < 625000) p.clk = LA_CLK_XTAL;
    esp_err_t res = capture_start(&p);
    printf("%s\n", res == ESP_OK ? "OK" : esp_err_to_name(res));
}

static void cmd_stop(int argc, char** argv) {
    capture_stop();
    printf("OK\n");
}

static void cmd_check(int argc, char** argv) {
    const capture_result_t* r = capture_get_result();
    if (!r->valid) {
        printf("no result\n");
        return;
    }
    const uint8_t* d = r->data;
    size_t         n = r->n;
    printf("samples=%u rate=%" PRIu32 " trigger=%lld anomalies=%" PRIu32 " overflows=%" PRIu32 "\n", (unsigned)n,
           r->rate_hz, (long long)r->trigger, r->anomalies, r->overflows);
    if (r->trigger >= 0 && (size_t)r->trigger < n) {
        size_t t = (size_t)r->trigger;
        printf("around trigger:");
        for (size_t i = (t >= 4 ? t - 4 : 0); i < t + 4 && i < n; i++) printf(" %02X", d[i]);
        printf("\n");
    }
    // Per channel edge counts and rising-edge period statistics
    int only = argc > 1 ? atoi(argv[1]) : -1;  // check <ch>: one channel, no decoders
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        if (only >= 0 && ch != only) continue;
        uint8_t  m     = 1 << ch;
        size_t   edges = 0, rises = 0;
        size_t   last_rise = 0;
        uint32_t pmin = UINT32_MAX, pmax = 0;
        uint64_t psum       = 0;
        size_t   pcount     = 0;
        size_t   i          = 0;
        uint8_t  cur        = d[0] & m;
        size_t   first_edge = SIZE_MAX;
        for (;;) {
            size_t j = dec_find_change(d, i + 1, n, m, cur);
            if (j >= n) break;
            if (!edges) first_edge = j;
            edges++;
            cur = d[j] & m;
            if (cur) {
                if (rises) {
                    uint32_t p = j - last_rise;
                    if (p < pmin) pmin = p;
                    if (p > pmax) pmax = p;
                    psum += p;
                    pcount++;
                }
                rises++;
                last_rise = j;
            }
            i = j;
        }
        if (pcount && pmin != pmax) {
            // list where the rising-edge period deviates from the most common value (gaps / glitches)
            uint32_t mode = (uint32_t)((double)psum / pcount + 0.5);
            size_t   bad = 0, prev = SIZE_MAX, k = 0;
            uint8_t  c2 = d[0] & m;
            for (;;) {
                size_t j = dec_find_change(d, k + 1, n, m, c2);
                if (j >= n) break;
                c2 = d[j] & m;
                if (c2) {
                    if (prev != SIZE_MAX) {
                        uint32_t p = j - prev;
                        if (p + 1 < mode || p > mode + 1) {
                            if (bad < 8)
                                printf("  D%d irregular period %u at %u (node offset %u)\n", ch, (unsigned)p,
                                       (unsigned)j, (unsigned)(j % 4032));
                            bad++;
                        }
                    }
                    prev = j;
                }
                k = j;
            }
            printf("  D%d: %u irregular periods\n", ch, (unsigned)bad);
        }
        if (pcount) {
            double avg = (double)psum / pcount;
            printf("D%d: edges=%u first=%lld period min=%" PRIu32 " max=%" PRIu32 " avg=%.3f samples (%.3f Hz)\n", ch,
                   (unsigned)edges, first_edge == SIZE_MAX ? -1LL : (long long)first_edge, pmin, pmax, avg,
                   r->rate_hz / avg);
        } else {
            printf("D%d: edges=%u first=%lld level=%d\n", ch, (unsigned)edges,
                   first_edge == SIZE_MAX ? -1LL : (long long)first_edge, (d[0] & m) ? 1 : 0);
        }
    }
    // Decoders
    for (int k = 0; k < LA_MAX_DECODERS && only < 0; k++) {
        const dec_config_t* cfg = &g_settings.dec[k];
        if (cfg->type == DEC_NONE) continue;
        dec_result_t res = {0};
        int          rc  = dec_run(cfg, d, n, r->rate_hz, &res);
        char         desc[64];
        dec_describe(cfg, desc, sizeof(desc));
        printf("decoder %d: %s rc=%d errors=%" PRIu32 "\n", k, desc, rc, res.errors);
        for (int row = 0; row < res.nrows; row++) {
            printf("  %s (%u):", res.rows[row].name, (unsigned)res.rows[row].count);
            for (size_t a = 0; a < res.rows[row].count && a < 40; a++) printf(" %s", res.rows[row].items[a].text);
            printf("\n");
        }
        dec_result_free(&res);
    }
}

static void cmd_gen(int argc, char** argv) {
    if (argc >= 2 && !strcmp(argv[1], "on")) {
        int idx = argc >= 3 ? atoi(argv[2]) : g_settings.gen_sq_idx;
        printf("%s\n", esp_err_to_name(siggen_start(idx)));
    } else if (argc >= 2 && !strcmp(argv[1], "off")) {
        printf("%s\n", esp_err_to_name(siggen_stop()));
    } else {
        printf("generator %s\n", siggen_is_running() ? "on" : "off");
    }
}

// dec <slot> none | uart <rx> <baud> [bits parity(n/e/o) stop(1/1.5/2)] | i2c <scl> <sda> |
//     spi <clk> <mosi> <miso> <cs> [mode bits]      (use - for an unused pin)
static uint8_t parse_pin(const char* s) {
    return (s[0] == '-') ? DEC_PIN_NONE : (uint8_t)atoi(s);
}

static void cmd_dec(int argc, char** argv) {
    if (argc < 3) {
        for (int i = 0; i < LA_MAX_DECODERS; i++) {
            char desc[64];
            dec_describe(&g_settings.dec[i], desc, sizeof(desc));
            printf("%d: %s\n", i, desc);
        }
        return;
    }
    int slot = atoi(argv[1]);
    if (slot < 0 || slot >= LA_MAX_DECODERS) {
        printf("ERR slot\n");
        return;
    }
    dec_config_t cfg;
    if (!strcmp(argv[2], "uart") && argc >= 5) {
        dec_config_defaults(&cfg, DEC_UART);
        cfg.uart.rx   = parse_pin(argv[3]);
        cfg.uart.baud = strtoul(argv[4], NULL, 0);
        if (argc >= 6) cfg.uart.data_bits = atoi(argv[5]);
        if (argc >= 7)
            cfg.uart.parity =
                argv[6][0] == 'e' ? DEC_PARITY_EVEN : (argv[6][0] == 'o' ? DEC_PARITY_ODD : DEC_PARITY_NONE);
        if (argc >= 8)
            cfg.uart.stop_bits =
                !strcmp(argv[7], "2") ? DEC_STOP_2 : (!strcmp(argv[7], "1.5") ? DEC_STOP_1_5 : DEC_STOP_1);
    } else if (!strcmp(argv[2], "i2c") && argc >= 5) {
        dec_config_defaults(&cfg, DEC_I2C);
        cfg.i2c.scl = parse_pin(argv[3]);
        cfg.i2c.sda = parse_pin(argv[4]);
    } else if (!strcmp(argv[2], "spi") && argc >= 7) {
        dec_config_defaults(&cfg, DEC_SPI);
        cfg.spi.clk  = parse_pin(argv[3]);
        cfg.spi.mosi = parse_pin(argv[4]);
        cfg.spi.miso = parse_pin(argv[5]);
        cfg.spi.cs   = parse_pin(argv[6]);
        if (argc >= 8) {
            int mode     = atoi(argv[7]);
            cfg.spi.cpol = (mode >> 1) & 1;
            cfg.spi.cpha = mode & 1;
        }
        if (argc >= 9) cfg.spi.word_bits = atoi(argv[8]);
    } else if (!strcmp(argv[2], "none")) {
        dec_config_defaults(&cfg, DEC_NONE);
    } else {
        printf(
            "usage: dec <slot> none|uart <rx> <baud> [bits par stop]|i2c <scl> <sda>|spi <clk> <mosi> <miso> <cs> "
            "[mode bits]\n");
        return;
    }
    const char* reason = NULL;
    if (!dec_config_valid(&cfg, &reason)) {
        printf("ERR %s\n", reason);
        return;
    }
    g_settings.dec[slot] = cfg;
    la_settings_save();
    printf("OK\n");
}

static void cmd_mem(int argc, char** argv) {
    printf("internal free=%u largest=%u | psram free=%u largest=%u | dma free=%u\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
}

static void cmd_help(int argc, char** argv) {
    for (int i = 0; i < s_num_cmds; i++) {
        printf("  %-8s %s\n", s_cmds[i].name, s_cmds[i].help);
    }
}

// ----- Task -----

static void execute(char* line) {
    char* argv[MAX_ARGS];
    int   argc = 0;
    char* save = NULL;
    for (char* tok = strtok_r(line, " \t", &save); tok && argc < MAX_ARGS; tok = strtok_r(NULL, " \t", &save)) {
        argv[argc++] = tok;
    }
    if (argc == 0) return;
    for (int i = 0; i < s_num_cmds; i++) {
        if (!strcmp(argv[0], s_cmds[i].name)) {
            s_cmds[i].fn(argc, argv);
            fflush(stdout);
            return;
        }
    }
    printf("ERR unknown command '%s'\n", argv[0]);
    fflush(stdout);
}

static void console_task(void* arg) {
    char   line[160];
    size_t len = 0;
    for (;;) {
        uint8_t buf[64];
        int     n = usb_serial_jtag_read_bytes(buf, sizeof(buf), portMAX_DELAY);
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r' || c == '\n') {
                line[len] = '\0';
                if (len) execute(line);
                len = 0;
            } else if (len < sizeof(line) - 1) {
                line[len++] = c;
            }
        }
    }
}

esp_err_t console_init(void) {
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.rx_buffer_size                  = 1024;
    cfg.tx_buffer_size                  = 4096;
    esp_err_t res                       = usb_serial_jtag_driver_install(&cfg);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install USB serial JTAG driver: %s", esp_err_to_name(res));
        return res;
    }
    usb_serial_jtag_vfs_use_driver();

    console_add_command("help", "list commands", cmd_help);
    console_add_command("key", "<name> [shift|ctrl|alt|fn]: inject a key", cmd_key);
    console_add_command("type", "<text>: inject characters", cmd_type);
    console_add_command("shot", "dump the screen", cmd_shot);
    console_add_command("fget", "<path>: dump a file as base64", cmd_fget);
    console_add_command("fput", "<path> <size>: receive a file (tools/la_remote.py fput)", cmd_fput);
    console_add_command("ls", "[dir]: list a directory", cmd_ls);
    console_add_command("uilock", "on|off: block UI drawing", cmd_uilock);
    console_add_command("uiset", "<rate> <depth> <trig> <ch> <pre> indices for the UI (debug)", cmd_uiset);
    console_add_command("stat", "capture status", cmd_stat);
    console_add_command("cap", "<rate> <depth> [trig ch pre]: start capture", cmd_cap);
    console_add_command("stop", "stop capture", cmd_stop);
    console_add_command("check", "analyse capture result", cmd_check);
    console_add_command("gen", "on [idx] | off: signal generator", cmd_gen);
    console_add_command("mem", "heap statistics", cmd_mem);
    console_add_command("dec", "<slot> none|uart|i2c|spi ...: configure a decoder", cmd_dec);

    xTaskCreatePinnedToCore(console_task, "console", 6144, NULL, 2, NULL, 0);
    return ESP_OK;
}
