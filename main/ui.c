// User interface: main loop, waveform viewer, live view and dialogs
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "ui.h"
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>
#include "bsp/input.h"
#include "capture.h"
#include "console.h"
#include "decoder.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "gfx.h"
#include "la_config.h"
#include "pax_codecs.h"
#include "siggen.h"
#include "srzip.h"
#include "storage.h"
#include "summary.h"
#include "view.h"
#include "widgets.h"

static const char* TAG = "ui";

#define INFOBAR_Y (SCREEN_H - HINTBAR_H - INFOBAR_H)
#define HINTBAR_Y (SCREEN_H - HINTBAR_H)

static view_t       s_view;
static summary_t    s_sum;
static dec_result_t s_dec[LA_MAX_DECODERS];
static char         s_source[STORAGE_MAX_NAME];  // file the data was loaded from / saved to ("" = unsaved capture)
static char         s_file_names[LA_NUM_CHANNELS][12];  // channel names from the loaded file ("" = none)
static bool         s_unsaved;
static char         s_msg[100];
static uint32_t     s_msg_col;
static int64_t      s_msg_until;
static char         s_measure[100];
static bool         s_measure_valid;
static char         s_filename[STORAGE_MAX_NAME];

// ---------------------------------------------------------------------------------------------------------------
// Helpers

static void set_msg(uint32_t col, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(s_msg, sizeof(s_msg), fmt, ap);
    va_end(ap);
    s_msg_col   = col;
    s_msg_until = esp_timer_get_time() + 5000000;
}

static uint32_t cur_rate(void) {
    return la_rates[g_settings.rate_idx].rate_hz;
}

static uint32_t cur_depth(void) {
    uint32_t d = la_depths[g_settings.depth_idx].samples;
    uint32_t m = capture_max_depth();
    return (m && d > m) ? m : d;
}

static const char* trig_short(void) {
    static const char* names[LA_TRIG_COUNT] = {"free", "rise", "fall", "edge", "high", "low"};
    return names[g_settings.trig_type < LA_TRIG_COUNT ? g_settings.trig_type : 0];
}

// Simple centred "busy" note on top of the current screen
static void busy(const char* text) {
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    int        w  = text_width(text) + 40;
    int        x  = (SCREEN_W - w) / 2;
    int        y  = SCREEN_H / 2 - 20;
    pax_simple_rect(fb, COL_ACCENT, x - 1, y - 1, w + 2, 42);
    pax_simple_rect(fb, COL_BAR, x, y, w, 40);
    draw_text(fb, COL_TEXT, x + 20, y + 11, text);
    gfx_blit();
    gfx_unlock();
}

// ---------------------------------------------------------------------------------------------------------------
// Data and decoders

static void free_decoders(void) {
    for (int i = 0; i < LA_MAX_DECODERS; i++) dec_result_free(&s_dec[i]);
    s_view.ndec_rows = 0;
}

static void update_channel_labels(void) {
    memset(s_view.ch_label, 0, sizeof(s_view.ch_label));
    for (int i = 0; i < LA_MAX_DECODERS; i++) {
        const dec_config_t* cfg = &g_settings.dec[i];
        if (cfg->type == DEC_NONE) continue;
        for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
            const char* role = dec_channel_role(cfg, ch);
            if (role && !s_view.ch_label[ch][0]) {
                snprintf(s_view.ch_label[ch], sizeof(s_view.ch_label[ch]), "%s", role);
            }
        }
    }
    // Channels without a decoder role show the name they have in the loaded file (e.g. set in PulseView)
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        if (!s_view.ch_label[ch][0] && s_file_names[ch][0]) {
            snprintf(s_view.ch_label[ch], sizeof(s_view.ch_label[ch]), "%s", s_file_names[ch]);
        }
    }
}

// Remember the channel names of a loaded file. The default name "D<n>" is skipped, and so is the "D<n>_" prefix
// that do_save puts in front of the label. NULL clears the names (new capture, failed load).
static void set_file_names(const srzip_info_t* info) {
    memset(s_file_names, 0, sizeof(s_file_names));
    for (int ch = 0; info && ch < LA_NUM_CHANNELS; ch++) {
        const char* name = info->channel_names[ch];
        char        def[8];
        size_t      len = snprintf(def, sizeof(def), "D%d", ch);
        if (!strncmp(name, def, len) && (name[len] == '\0' || name[len] == '_')) {
            name += name[len] ? len + 1 : len;
        }
        snprintf(s_file_names[ch], sizeof(s_file_names[ch]), "%s", name);
    }
}

static void run_decoders(void) {
    free_decoders();
    update_channel_labels();
    const capture_result_t* r = capture_get_result();
    if (!r->valid || r->n == 0) return;
    bool any = false;
    for (int i = 0; i < LA_MAX_DECODERS; i++) any |= g_settings.dec[i].type != DEC_NONE;
    if (!any) return;
    busy("Decoding...");
    int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < LA_MAX_DECODERS; i++) {
        const dec_config_t* cfg = &g_settings.dec[i];
        if (cfg->type == DEC_NONE || !dec_config_valid(cfg, NULL)) continue;
        dec_run(cfg, r->data, r->n, r->rate_hz, &s_dec[i]);
        for (int row = 0; row < s_dec[i].nrows && s_view.ndec_rows < LA_MAX_DECODERS * DEC_MAX_ROWS; row++) {
            s_view.dec_rows[s_view.ndec_rows++] = (view_dec_row_t){.row = &s_dec[i].rows[row], .dec_idx = i};
        }
    }
    ESP_LOGI(TAG, "Decoders took %lld ms", (esp_timer_get_time() - t0) / 1000);
    if (s_view.sel >= view_num_rows(&s_view)) s_view.sel = view_num_rows(&s_view) - 1;
}

static void drop_data(void) {
    free_decoders();
    summary_free(&s_sum);
    s_view.data    = NULL;
    s_view.n       = 0;
    s_view.sum     = NULL;
    s_view.trigger = -1;
}

// Called after a capture or load: build the summary, run the decoders and show everything
static void data_changed(void) {
    const capture_result_t* r = capture_get_result();
    drop_data();
    s_measure_valid = false;
    s_view.cur_a    = -1;
    s_view.cur_b    = -1;
    if (r->valid && r->n > 0) {
        busy("Preparing view...");
        s_view.data    = r->data;
        s_view.n       = r->n;
        s_view.rate    = r->rate_hz;
        s_view.trigger = r->trigger;
        if (summary_build(&s_sum, r->data, r->n)) s_view.sum = &s_sum;
    }
    run_decoders();
    view_fit(&s_view);
}

// ---------------------------------------------------------------------------------------------------------------
// Bars

static void draw_badge(pax_buf_t* fb, int* x, uint32_t bg, uint32_t fg, const char* text) {
    int w = text_width(text) + 10;
    pax_simple_rect(fb, bg, *x, 2, w, TOPBAR_H - 4);
    draw_text(fb, fg, *x + 5, 3, text);
    *x += w + 10;
}

static void draw_topbar(pax_buf_t* fb, const capture_status_t* st) {
    pax_simple_rect(fb, COL_BAR, 0, 0, SCREEN_W, TOPBAR_H);
    int x = 6;
    draw_text(fb, COL_ACCENT, x, 3, "LOGIC");
    x += text_width("LOGIC") + 10;

    char buf[64];
    if (st && st->state != CAP_STATE_IDLE && st->state != CAP_STATE_DONE && st->state != CAP_STATE_ERROR) {
        static const char* names[] = {"IDLE",      "STARTING", "PRE-TRIG", "ARMED",
                                      "CAPTURING", "STOPPING", "DONE",     "ERROR"};
        uint32_t           bg      = st->state == CAP_STATE_ARMED ? COL_WARN : COL_ERR;
        if (st->state == CAP_STATE_ARMED && ((esp_timer_get_time() / 500000) & 1)) bg = 0xFF806010;
        draw_badge(fb, &x, bg, 0xFF000000, names[st->state]);
        char r[16];
        la_format_rate(r, sizeof(r), st->rate_hz);
        snprintf(buf, sizeof(buf), "%s %s", r, la_depths[g_settings.depth_idx].label);
        draw_text(fb, COL_TEXT, x, 3, buf);
        x += text_width(buf) + 14;
    } else if (s_view.n) {
        draw_badge(fb, &x, COL_OK, 0xFF000000, s_unsaved ? "CAPTURE" : "FILE");
        char r[16], c[16], t[24];
        la_format_rate(r, sizeof(r), s_view.rate);
        la_format_count(c, sizeof(c), s_view.n);
        la_format_time(t, sizeof(t), s_view.rate ? (double)s_view.n / s_view.rate : 0);
        snprintf(buf, sizeof(buf), "%s %s %s", r, c, t);
        draw_text(fb, COL_TEXT, x, 3, buf);
        x += text_width(buf) + 14;
    } else {
        draw_badge(fb, &x, COL_BORDER_DIM, COL_TEXT, "IDLE");
    }

    // Right side indicators
    int         rx  = SCREEN_W - 6;
    const char* sd  = "SD";
    rx             -= text_width(sd);
    draw_text(fb, storage_available(LA_LOC_SD) ? COL_OK : COL_BORDER_DIM, rx, 3, sd);
    if (siggen_is_running()) {
        rx -= text_width("GEN") + 12;
        draw_text(fb, COL_ERR, rx, 3, "GEN");
    }

    // Trigger setting, in the space that is left (without the "trig: " prefix if needed)
    if (g_settings.trig_type == LA_TRIG_NONE) {
        snprintf(buf, sizeof(buf), "trig: none");
    } else {
        snprintf(buf, sizeof(buf), "trig: %s D%d", trig_short(), g_settings.trig_ch);
    }
    const char* trig = buf;
    if (x + text_width(trig) > rx - 12) trig += strlen("trig: ");
    if (x + text_width(trig) <= rx - 12) {
        draw_text(fb, g_settings.trig_type == LA_TRIG_NONE ? COL_TEXT_DIM : COL_TRIGGER, x, 3, trig);
    }
}

static void draw_infobar(pax_buf_t* fb, const char* override, uint32_t override_col) {
    pax_simple_rect(fb, COL_BAR_DARK, 0, INFOBAR_Y, SCREEN_W, INFOBAR_H);
    pax_simple_rect(fb, COL_GRID, 0, INFOBAR_Y, SCREEN_W, 1);
    int ty = INFOBAR_Y + (INFOBAR_H - FONT_SIZE) / 2 + 1;
    if (override) {
        draw_text(fb, override_col, 6, ty, override);
        return;
    }
    if (s_msg[0] && esp_timer_get_time() < s_msg_until) {
        draw_text(fb, s_msg_col, 6, ty, s_msg);
        return;
    }
    if (s_measure_valid) {
        draw_text(fb, COL_CURSOR_A, 6, ty, s_measure);
        return;
    }
    if (!s_view.n) {
        draw_text(fb, COL_TEXT_DIM, 6, ty, "Press H for help");
        return;
    }
    char   buf[100], t[24], span[24];
    double c = view_center_sample(&s_view);
    la_format_time(t, sizeof(t), view_sample_time(&s_view, c));
    la_format_time(span, sizeof(span), s_view.spp * PLOT_W / s_view.rate);
    snprintf(buf, sizeof(buf), "@%s%s  span %s", t[0] == '-' ? "" : "+", t, span);
    draw_text(fb, COL_TEXT, 6, ty, buf);

    // Cursor readout (right aligned)
    buf[0] = 0;
    if (s_view.cur_a >= 0 && s_view.cur_b >= 0) {
        double dt = fabs((double)(s_view.cur_b - s_view.cur_a)) / s_view.rate;
        char   d[24], f[24];
        la_format_time(d, sizeof(d), dt);
        if (dt > 0) {
            la_format_rate(f, sizeof(f), (uint32_t)lround(1.0 / dt));
            snprintf(buf, sizeof(buf), "|B-A| %s  %s", d, f);
        } else {
            snprintf(buf, sizeof(buf), "|B-A| 0");
        }
    } else if (s_view.cur_a >= 0 || s_view.cur_b >= 0) {
        int64_t cur = s_view.cur_a >= 0 ? s_view.cur_a : s_view.cur_b;
        char    d[24];
        la_format_time(d, sizeof(d), (c - (double)cur) / s_view.rate);
        snprintf(buf, sizeof(buf), "%c->centre %s", s_view.cur_a >= 0 ? 'A' : 'B', d);
    }
    if (buf[0]) draw_text(fb, COL_CURSOR_B, SCREEN_W - 6 - text_width(buf), ty, buf);
}

// Symbols of the F1..F6 keys: the launcher's 32x32 icons in /int/icons. The symbols fill only the middle 20x20,
// so that part is cut out and drawn at full size in the hint bar. Keys without an icon are shown by name.
#define KEY_ICON_SRC  32
#define KEY_ICON_SIZE 20
#define NUM_KEY_ICONS 6

static pax_buf_t s_key_icon[NUM_KEY_ICONS];
static bool      s_key_icon_ok[NUM_KEY_ICONS];

static void load_key_icons(void) {
    void* src_mem = malloc(KEY_ICON_SRC * KEY_ICON_SRC * 4);
    if (!src_mem) return;
    int off = (KEY_ICON_SRC - KEY_ICON_SIZE) / 2;
    for (int i = 0; i < NUM_KEY_ICONS; i++) {
        char path[32];
        snprintf(path, sizeof(path), "/int/icons/f%d.png", i + 1);
        FILE* fd = fopen(path, "rb");
        if (!fd) {
            ESP_LOGW(TAG, "%s not found: the hint bar shows the key name", path);
            continue;
        }
        pax_buf_t src;
        memset(src_mem, 0, KEY_ICON_SRC * KEY_ICON_SRC * 4);  // transparent
        pax_buf_init(&src, src_mem, KEY_ICON_SRC, KEY_ICON_SRC, PAX_BUF_32_8888ARGB);
        bool  ok  = pax_insert_png_fd(&src, fd, 0, 0, 0);
        void* mem = ok ? malloc(KEY_ICON_SIZE * KEY_ICON_SIZE * 4) : NULL;
        fclose(fd);
        if (mem) {
            pax_buf_init(&s_key_icon[i], mem, KEY_ICON_SIZE, KEY_ICON_SIZE, PAX_BUF_32_8888ARGB);
            for (int y = 0; y < KEY_ICON_SIZE; y++) {
                for (int x = 0; x < KEY_ICON_SIZE; x++) {
                    pax_set_pixel(&s_key_icon[i], pax_get_pixel(&src, x + off, y + off), x, y);
                }
            }
            s_key_icon_ok[i] = true;
        } else {
            ESP_LOGW(TAG, "%s could not be decoded: the hint bar shows the key name", path);
        }
        pax_buf_destroy(&src);  // src_mem is ours: destroy does not free it
    }
    free(src_mem);
}

// Draw a key at x (its symbol, or its name in a box) and advance x past it
static void draw_key(pax_buf_t* fb, int* x, const char* name) {
    int fkey = (name[0] == 'F' && name[1] >= '1' && name[1] <= '6' && !name[2]) ? name[1] - '1' : -1;
    if (fkey >= 0 && s_key_icon_ok[fkey]) {
        pax_draw_image(fb, &s_key_icon[fkey], *x, HINTBAR_Y + (HINTBAR_H - KEY_ICON_SIZE) / 2);
        *x += KEY_ICON_SIZE;
        return;
    }
    int ty = HINTBAR_Y + (HINTBAR_H - FONT_SIZE) / 2 + 1;
    int kw = text_width(name) + 6;
    pax_simple_rect(fb, COL_ACCENT, *x, HINTBAR_Y + 2, kw, HINTBAR_H - 4);
    draw_text(fb, 0xFF000000, *x + 3, ty, name);
    *x += kw;
}

static void draw_hintbar(pax_buf_t* fb, bool capturing) {
    pax_simple_rect(fb, COL_BAR, 0, HINTBAR_Y, SCREEN_W, HINTBAR_H);
    int ty = HINTBAR_Y + (HINTBAR_H - FONT_SIZE) / 2 + 1;
    int x  = 6;
    if (capturing) {
        draw_text(fb, COL_TEXT, x, ty, "Space / ");
        x += text_width("Space / ");
        draw_key(fb, &x, "F2");
        draw_text(fb, COL_TEXT, x, ty, " / Esc: stop capture");
        return;
    }
    // In the order of the keys on the keyboard
    static const char* keys[][2] = {
        {"F1", "Exit"},  {"F2", "Run"},   {"F3", "Setup"}, {"F4", "Decode"},
        {"F5", "Files"}, {"F6", "Tools"}, {"H", "Help"},
    };
    x = 4;
    for (size_t i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
        draw_key(fb, &x, keys[i][0]);
        x += 5;
        draw_text(fb, COL_TEXT, x, ty, keys[i][1]);
        x += text_width(keys[i][1]) + 16;
    }
}

static int64_t s_draw_us, s_blit_us;

// Above this sample rate the PSRAM bus has no room to spare while capturing: drawing and the display transfer
// (CPU and DMA2D bursts) make the PARLIO FIFO overflow. The display is not updated during such captures.
#define LIVE_VIEW_MAX_RATE 100000000

static bool display_paused(void) {
    if (!capture_is_running()) return false;
    capture_status_t st;
    capture_get_status(&st);
    return st.rate_hz > LIVE_VIEW_MAX_RATE;
}

static void redraw(void) {
    if (display_paused()) return;  // e.g. a capture started from the console
    int64_t t0 = esp_timer_get_time();
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    draw_topbar(fb, NULL);
    view_draw(fb, &s_view);
    draw_infobar(fb, NULL, 0);
    draw_hintbar(fb, false);
    int64_t t1 = esp_timer_get_time();
    gfx_blit();
    gfx_unlock();
    s_draw_us = t1 - t0;
    s_blit_us = esp_timer_get_time() - t1;
}

static void cmd_perf(int argc, char** argv) {
    printf("last frame: draw %lld us, blit %lld us, spp %.3f\n", s_draw_us, s_blit_us, s_view.spp);
}

// ---------------------------------------------------------------------------------------------------------------
// Edge search and measurements

static int64_t find_change_back(const uint8_t* s, size_t k, uint8_t mask, uint8_t ref) {
    // largest j < k with (s[j] & mask) != ref, or -1
    ref      &= mask;
    size_t j  = k;
    while (j > 0 && ((uintptr_t)(s + j) & 7)) {
        j--;
        if ((s[j] & mask) != ref) return (int64_t)j;
    }
    const uint64_t m64 = 0x0101010101010101ULL * mask;
    const uint64_t r64 = 0x0101010101010101ULL * ref;
    while (j >= 8) {
        uint64_t w = *(const uint64_t*)(s + j - 8);
        if ((w & m64) != r64) break;
        j -= 8;
    }
    while (j > 0) {
        j--;
        if ((s[j] & mask) != ref) return (int64_t)j;
    }
    return -1;
}

static size_t center_index(void) {
    double c = view_center_sample(&s_view);
    if (c < 0) c = 0;
    size_t i = (size_t)llround(c);
    if (i >= s_view.n) i = s_view.n - 1;
    return i;
}

static void jump_edge(int dir) {
    if (!s_view.n) return;
    size_t c = center_index();
    if (s_view.sel < LA_NUM_CHANNELS) {
        uint8_t mask = 1 << s_view.sel;
        // skip at least one pixel so that the view always moves
        size_t  skip = s_view.spp > 1 ? (size_t)s_view.spp : 1;
        if (dir > 0) {
            size_t from = c + skip;
            if (from >= s_view.n) return;
            size_t i = dec_find_change(s_view.data, from, s_view.n, mask, s_view.data[from - 1]);
            if (i >= s_view.n) {
                set_msg(COL_TEXT_DIM, "No further edges on D%d", s_view.sel);
                return;
            }
            view_center_on(&s_view, (double)i);
        } else {
            if (c < skip) return;
            size_t  k = c - skip + 1;  // search for the last edge at a position < k
            int64_t j = find_change_back(s_view.data, k - 1, mask, s_view.data[k - 1]);
            if (j < 0) {
                set_msg(COL_TEXT_DIM, "No earlier edges on D%d", s_view.sel);
                return;
            }
            view_center_on(&s_view, (double)(j + 1));
        }
    } else {
        const dec_row_t* row = s_view.dec_rows[s_view.sel - LA_NUM_CHANNELS].row;
        if (!row || !row->count) return;
        // first annotation starting after the centre / last one starting before it
        size_t lo = 0, hi = row->count;
        while (lo < hi) {
            size_t mid = (lo + hi) / 2;
            if (row->items[mid].start <= c)
                lo = mid + 1;
            else
                hi = mid;
        }
        size_t idx;
        if (dir > 0) {
            if (lo >= row->count) return;
            idx = lo;
        } else {
            // lo-1 is the last with start <= c; if the centre is on it, go one further back
            if (lo == 0) return;
            idx        = lo - 1;
            double mid = (row->items[idx].start + row->items[idx].end) / 2.0;
            if (fabs(mid - view_center_sample(&s_view)) < 1.0 || row->items[idx].start == c) {
                if (idx == 0) return;
                idx--;
            }
        }
        const dec_ann_t* a = &row->items[idx];
        view_center_on(&s_view, (a->start + a->end) / 2.0);
    }
    s_measure_valid = false;
}

static void measure(void) {
    if (!s_view.n) return;
    if (s_view.sel >= LA_NUM_CHANNELS) {
        set_msg(COL_TEXT_DIM, "Select a channel (D0-D7) to measure");
        return;
    }
    int            ch        = s_view.sel;
    uint8_t        mask      = 1 << ch;
    const uint8_t* d         = s_view.data;
    size_t         n         = s_view.n;
    size_t         c         = center_index();
    uint8_t        level     = d[c] & mask;
    int64_t        jb        = c > 0 ? find_change_back(d, c, mask, level) : -1;
    size_t         p         = jb >= 0 ? (size_t)jb + 1 : 0;
    size_t         e1        = dec_find_change(d, c + 1, n, mask, level);
    size_t         e2        = e1 < n ? dec_find_change(d, e1 + 1, n, mask, level ^ mask) : n;
    bool           have_cur  = jb >= 0 && e1 < n;
    bool           have_next = e1 < n && e2 < n;
    double         rate      = s_view.rate;
    char           a[24], b[24];
    if (have_cur && have_next) {
        double cur = (e1 - p) / rate, nxt = (e2 - e1) / rate, per = (e2 - p) / rate;
        double hi = level ? cur : nxt;
        char   f[24];
        la_format_time(a, sizeof(a), level ? cur : nxt);
        la_format_time(b, sizeof(b), level ? nxt : cur);
        la_format_rate(f, sizeof(f), (uint32_t)lround(1.0 / per));
        snprintf(s_measure, sizeof(s_measure), "D%d H %s L %s  %s  %.1f%%", ch, a, b, f, 100.0 * hi / per);
    } else if (have_cur) {
        la_format_time(a, sizeof(a), (e1 - p) / rate);
        snprintf(s_measure, sizeof(s_measure), "D%d %s pulse: %s", ch, level ? "high" : "low", a);
    } else {
        snprintf(s_measure, sizeof(s_measure), "D%d: no complete pulse around the centre (level %s)", ch,
                 level ? "high" : "low");
    }
    s_measure_valid = true;
}

// ---------------------------------------------------------------------------------------------------------------
// Annotation list

static void dlg_annotations(void) {
    int dr = s_view.sel - LA_NUM_CHANNELS;
    if (dr < 0) dr = 0;
    if (dr >= s_view.ndec_rows) {
        set_msg(COL_TEXT_DIM, "No decoder rows (configure decoders with F4)");
        return;
    }
    const dec_row_t* row = s_view.dec_rows[dr].row;
    if (!row || row->count == 0) {
        set_msg(COL_TEXT_DIM, "No annotations in this row");
        return;
    }
    widget_dim();
    const int x = 60, y = 24, w = 680, h = 432, ih = 24;
    const int list_y  = y + WIDGET_TITLE_H + 6;
    const int visible = (h - WIDGET_TITLE_H - 40) / ih;
    size_t    sel     = dec_row_find(row, (uint32_t)center_index());
    if (sel >= row->count) sel = row->count - 1;
    size_t top = sel > (size_t)visible / 2 ? sel - visible / 2 : 0;
    char   title[64];
    snprintf(title, sizeof(title), "%d %s - %u annotations%s", s_view.dec_rows[dr].dec_idx + 1, row->name,
             (unsigned)row->count, row->overflow ? " (limit reached)" : "");
    static const uint32_t kind_cols[ANN_KIND_COUNT] = {COL_TEXT,   0xFFFFD36B, 0xFF8CF0A8, 0xFF8CF0A8,
                                                       0xFF9FE07A, 0xFFFFA070, COL_ERR};
    for (;;) {
        if (sel < top) top = sel;
        if (sel >= top + visible) top = sel - visible + 1;
        gfx_lock();
        pax_buf_t* fb = gfx_fb();
        widget_panel(fb, x, y, w, h, title);
        for (int r = 0; r < visible && top + r < row->count; r++) {
            const dec_ann_t* a  = &row->items[top + r];
            int              ry = list_y + r * ih;
            if (top + r == sel) pax_simple_rect(fb, COL_BG_SEL, x + 4, ry, w - 8, ih);
            char t[24], line[64];
            la_format_time(t, sizeof(t), view_sample_time(&s_view, a->start));
            snprintf(line, sizeof(line), "%7u %14s", (unsigned)(top + r), t);
            draw_text(fb, COL_TEXT_DIM, x + 10, ry + 3, line);
            draw_text(fb, kind_cols[a->kind], x + 10 + text_width(line) + 20, ry + 3, a->text);
        }
        draw_text(fb, COL_TEXT_DIM, x + 10, y + h - FONT_SIZE - 6, "Up/Down/PgUp/PgDn  Enter = go to  Esc = close");
        gfx_blit();
        gfx_unlock();

        bsp_input_event_t ev;
        if (!widget_get_event(&ev, UINT32_MAX)) continue;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_ESC)) break;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_UP) && sel > 0) sel--;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_DOWN) && sel + 1 < row->count) sel++;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_PGUP)) sel = sel > (size_t)visible ? sel - visible : 0;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_PGDN)) {
            sel = sel + visible < row->count ? sel + visible : row->count - 1;
        }
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_HOME)) sel = 0;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_END)) sel = row->count - 1;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_RETURN)) {
            const dec_ann_t* a     = &row->items[sel];
            double           width = (double)(a->end - a->start);
            // zoom in so the annotation is clearly visible (about 1/6 of the screen) if it is too small now
            if (width / s_view.spp < 60) s_view.spp = width * 6 / PLOT_W;
            view_clamp(&s_view);
            view_center_on(&s_view, (a->start + a->end) / 2.0);
            break;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Help

static void dlg_help(void) {
    static const char* lines[] = {
        "F2 / Space    start / stop a capture",
        "F3            capture settings (rate, samples, trigger)",
        "F4            protocol decoders (UART, I2C, SPI)",
        "F5            save / load / delete .sr files (PulseView)",
        "F6            tools: system info, reset settings",
        "Left/Right    pan (Shift: one screen)",
        "Up/Down       select channel or decoder row",
        "+ / -         zoom in / out around the centre line",
        "0             fit the whole capture",
        "Home / End    go to the start / end",
        "t             go to the trigger",
        ", / .         previous / next edge (or annotation)",
        "a / b         put cursor A / B at the centre",
        "z / x         zoom to cursors A-B / clear cursors",
        "m             measure pulse, frequency and duty cycle",
        "l / Enter     list the annotations of a decoder row",
        "F1            back to the launcher",
    };
    widget_dim();
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    widget_panel(fb, 40, 20, 720, 440, "Keys");
    for (size_t i = 0; i < sizeof(lines) / sizeof(lines[0]); i++) {
        draw_text(fb, COL_TEXT, 54, 20 + WIDGET_TITLE_H + 8 + i * 22, lines[i]);
    }
    gfx_blit();
    gfx_unlock();
    bsp_input_event_t ev;
    for (;;) {
        if (!widget_get_event(&ev, UINT32_MAX)) continue;
        if ((ev.type == INPUT_EVENT_TYPE_NAVIGATION && ev.args_navigation.state) || ev_char(&ev)) break;
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Capture

static uint64_t live_window(const capture_status_t* st) {
    uint64_t win  = st->rate_hz / 20;  // 50 ms
    uint64_t minw = PLOT_W * 8;
    if (win < minw) win = minw;
    uint64_t maxw = st->ring_size > 8 * 4032 ? st->ring_size - 4 * 4032 : st->ring_size / 2;
    if (win > maxw) win = maxw;
    if (win > st->total) win = st->total;
    return win;
}

static void draw_live(const capture_status_t* st) {
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    draw_topbar(fb, st);
    // Progress bar under the top bar
    view_t lv = s_view;
    lv.rate   = st->rate_hz;
    view_draw_live(fb, &lv, st->ring, st->ring_size, st->total, live_window(st), st->levels);
    char info[100], a[16], b[16];
    if (st->state == CAP_STATE_ARMED || st->state == CAP_STATE_PRETRIG) {
        la_format_count(a, sizeof(a), st->total);
        snprintf(info, sizeof(info), "Waiting for trigger (%s D%d)...  %s samples seen", trig_short(),
                 g_settings.trig_ch, a);
        if (st->state == CAP_STATE_PRETRIG) snprintf(info, sizeof(info), "Filling pre-trigger buffer...");
        draw_infobar(fb, info, COL_WARN);
    } else {
        float frac = st->needed ? (float)st->total / st->needed : 0;
        if (frac > 1) frac = 1;
        snprintf(a, sizeof(a), "%.1fM", st->total / 1e6);
        snprintf(b, sizeof(b), "%.1fM", st->needed / 1e6);
        snprintf(info, sizeof(info), "Capturing %s / %s samples (%d%%)", a, b, (int)(frac * 100));
        draw_infobar(fb, info, COL_TEXT);
        pax_simple_rect(fb, COL_ACCENT, 0, INFOBAR_Y, SCREEN_W * frac, 2);
    }
    draw_hintbar(fb, true);
    gfx_blit();
    gfx_unlock();
}

// Shown (once) instead of the live view for captures above LIVE_VIEW_MAX_RATE
static void draw_paused(const capture_params_t* p) {
    gfx_lock();
    pax_buf_t*       fb = gfx_fb();
    capture_status_t st = {.state = CAP_STATE_CAPTURING, .rate_hz = p->rate_hz};
    draw_topbar(fb, &st);
    pax_simple_rect(fb, COL_BG, 0, TOPBAR_H, SCREEN_W, SCREEN_H - TOPBAR_H - HINTBAR_H);
    int w = 600, h = 170, x = (SCREEN_W - w) / 2, y = TOPBAR_H + (SCREEN_H - TOPBAR_H - HINTBAR_H - h) / 2;
    widget_panel(fb, x, y, w, h, "Capturing");
    char r[16], line[80];
    la_format_rate(r, sizeof(r), p->rate_hz);
    snprintf(line, sizeof(line), "%s, %s samples", r, la_depths[g_settings.depth_idx].label);
    draw_text(fb, COL_TEXT, x + 16, y + WIDGET_TITLE_H + 14, line);
    if (p->trig_type != LA_TRIG_NONE) {
        snprintf(line, sizeof(line), "Trigger: %s on D%d", trig_short(), p->trig_ch);
        draw_text(fb, COL_TRIGGER, x + 16, y + WIDGET_TITLE_H + 40, line);
    }
    draw_text(fb, COL_TEXT_DIM, x + 16, y + WIDGET_TITLE_H + 74, "The display is paused while capturing,");
    draw_text(fb, COL_TEXT_DIM, x + 16, y + WIDGET_TITLE_H + 96, "the capture needs the full memory bus.");
    draw_hintbar(fb, true);
    gfx_blit();
    gfx_unlock();
    vTaskDelay(pdMS_TO_TICKS(50));  // let the display transfer finish before the capture starts
}

static void start_capture(void) {
    if (capture_is_running()) return;
    capture_params_t p = {
        .rate_hz         = cur_rate(),
        .clk             = la_rates[g_settings.rate_idx].clk,
        .depth           = cur_depth(),
        .trig_type       = g_settings.trig_type,
        .trig_ch         = g_settings.trig_ch,
        .pretrig_percent = la_pretrig_percent[g_settings.pretrig_idx],
        .bias            = g_settings.bias,
    };
    drop_data();
    s_measure_valid = false;
    bool paused     = p.rate_hz > LIVE_VIEW_MAX_RATE;
    if (paused) draw_paused(&p);
    esp_err_t res = capture_start(&p);
    if (res != ESP_OK) {
        set_msg(COL_ERR, "Capture failed to start: %s", esp_err_to_name(res));
        data_changed();
        return;
    }
    capture_status_t st;
    bool             stop_sent = false;
    for (;;) {
        capture_get_status(&st);
        if (st.state == CAP_STATE_DONE || st.state == CAP_STATE_ERROR || st.state == CAP_STATE_IDLE) break;
        // Fast captures at high rates: don't load PSRAM with drawing while the DMA is busy
        bool quick = paused || ((double)p.depth / p.rate_hz < 0.3 && st.state == CAP_STATE_CAPTURING);
        if (!quick) draw_live(&st);
        bsp_input_event_t ev;
        if (widget_get_event(&ev, quick ? 20 : 100)) {
            if (!stop_sent && (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_F2) || ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_ESC) ||
                               ev_char(&ev) == ' ')) {
                capture_stop();
                stop_sent = true;
            }
        }
    }
    if (st.state == CAP_STATE_ERROR) {
        set_msg(COL_ERR, "Capture error: %s", esp_err_to_name(st.error));
    }
    s_source[0] = 0;
    s_unsaved   = true;
    set_file_names(NULL);
    data_changed();
    const capture_result_t* r = capture_get_result();
    if (r->valid && (r->anomalies || r->overflows)) {
        set_msg(COL_WARN, "Warning: samples lost (%lu overflows), try a lower rate",
                (unsigned long)(r->overflows + r->anomalies));
    } else if (r->valid) {
        char c[16];
        la_format_count(c, sizeof(c), r->n);
        if (r->trigger >= 0) {
            set_msg(COL_OK, "Captured %s samples, triggered", c);
            view_center_on(&s_view, (double)r->trigger);
        } else if (p.trig_type != LA_TRIG_NONE) {
            set_msg(COL_WARN, "Captured %s samples, stopped before the trigger", c);
        } else {
            set_msg(COL_OK, "Captured %s samples", c);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// F3: capture settings

enum {
    ID_RATE = 1,
    ID_DEPTH,
    ID_TRIG,
    ID_TRIG_CH,
    ID_PRE,
    ID_BIAS,
    ID_DURATION,
    ID_START,
};

static int max_depth_idx(void) {
    uint32_t m   = capture_max_depth();
    int      idx = 0;
    for (size_t i = 0; i < la_num_depths; i++) {
        if (!m || la_depths[i].samples <= m) idx = i;
    }
    return idx;
}

static void capture_value(form_t* f, const form_item_t* it, char* buf, size_t len) {
    char t[24];
    switch (it->id) {
        case ID_RATE:
            snprintf(buf, len, "%s", la_rates[g_settings.rate_idx].label);
            break;
        case ID_DEPTH:
            snprintf(buf, len, "%s", la_depths[g_settings.depth_idx].label);
            break;
        case ID_TRIG:
            snprintf(buf, len, "%s", la_trigger_names[g_settings.trig_type]);
            break;
        case ID_TRIG_CH:
            if (s_view.ch_label[g_settings.trig_ch][0]) {
                snprintf(buf, len, "D%d (%s)", g_settings.trig_ch, s_view.ch_label[g_settings.trig_ch]);
            } else {
                snprintf(buf, len, "D%d", g_settings.trig_ch);
            }
            break;
        case ID_PRE:
            snprintf(buf, len, "%d %%", la_pretrig_percent[g_settings.pretrig_idx]);
            break;
        case ID_BIAS:
            snprintf(buf, len, "%s", la_bias_names[g_settings.bias]);
            break;
        case ID_DURATION:
            la_format_time(t, sizeof(t), (double)cur_depth() / cur_rate());
            snprintf(buf, len, "%s", t);
            break;
        default:
            break;
    }
}

// Step a list index, stopping at the first and last entry
static int step_clamp(int v, int delta, int count) {
    v += delta;
    if (v < 0) v = 0;
    if (v >= count) v = count - 1;
    return v;
}

static void capture_footer(form_t* f) {
    if (cur_rate() > LIVE_VIEW_MAX_RATE) {
        snprintf(f->footer, sizeof(f->footer), "No live view: the display pauses while capturing");
        f->footer_col = COL_WARN;
    } else {
        f->footer[0] = 0;
    }
}

static void capture_change(form_t* f, const form_item_t* it, int delta) {
    int d1 = delta > 0 ? 1 : -1;
    switch (it->id) {
        case ID_RATE:
            g_settings.rate_idx = step_clamp(g_settings.rate_idx, d1, la_num_rates);
            break;
        case ID_DEPTH:
            g_settings.depth_idx = step_clamp(g_settings.depth_idx, d1, max_depth_idx() + 1);
            break;
        case ID_TRIG:
            g_settings.trig_type = step_clamp(g_settings.trig_type, d1, LA_TRIG_COUNT);
            break;
        case ID_TRIG_CH:
            g_settings.trig_ch = step_clamp(g_settings.trig_ch, d1, LA_NUM_CHANNELS);
            break;
        case ID_PRE:
            g_settings.pretrig_idx = step_clamp(g_settings.pretrig_idx, d1, la_num_pretrig);
            break;
        case ID_BIAS:
            g_settings.bias = step_clamp(g_settings.bias, d1, LA_BIAS_COUNT);
            break;
        default:
            break;
    }
    capture_footer(f);
}

static bool s_start_requested;

static form_result_t capture_enter(form_t* f, const form_item_t* it) {
    if (it->id == ID_START) {
        s_start_requested = true;
        return FORM_CLOSE;
    }
    return FORM_STAY;
}

static bool dlg_capture(void) {
    static form_t f;
    memset(&f, 0, sizeof(f));
    f.title   = "Capture settings";
    f.value   = capture_value;
    f.change  = capture_change;
    f.enter   = capture_enter;
    f.label_w = 220;
    f.hint    = "Up/Down select  Left/Right change  Esc close";
    form_add(&f, FORM_VALUE, ID_RATE, "Sample rate");
    form_add(&f, FORM_VALUE, ID_DEPTH, "Samples");
    form_add(&f, FORM_INFO, ID_DURATION, "Duration");
    form_add(&f, FORM_VALUE, ID_TRIG, "Trigger");
    form_add(&f, FORM_VALUE, ID_TRIG_CH, "Trigger pin");
    form_add(&f, FORM_VALUE, ID_PRE, "Pre-trigger");
    form_add(&f, FORM_VALUE, ID_BIAS, "Input bias");
    form_add(&f, FORM_INFO, 0, "");
    form_add(&f, FORM_ACTION, ID_START, "Start capture");
    if (g_settings.depth_idx > max_depth_idx()) g_settings.depth_idx = max_depth_idx();
    capture_footer(&f);
    s_start_requested = false;
    widget_dim();
    form_run(&f);
    la_settings_save();
    return s_start_requested;
}

// ---------------------------------------------------------------------------------------------------------------
// F4: decoders

enum {
    ID_SLOT = 100,
    ID_TYPE,
    ID_FMT,
    ID_U_RX,
    ID_U_BAUD,
    ID_U_BITS,
    ID_U_PAR,
    ID_U_STOP,
    ID_U_ORDER,
    ID_U_INV,
    ID_I_SCL,
    ID_I_SDA,
    ID_S_CLK,
    ID_S_MOSI,
    ID_S_MISO,
    ID_S_CS,
    ID_S_MODE,
    ID_S_CSPOL,
    ID_S_BITS,
    ID_S_ORDER,
};

static const uint32_t baud_presets[] = {300,    1200,    2400,    4800,    9600,   19200,  38400,
                                        57600,  74880,   115200,  230400,  250000, 460800, 500000,
                                        921600, 1000000, 1500000, 2000000, 3000000};
#define NUM_BAUDS (sizeof(baud_presets) / sizeof(baud_presets[0]))

typedef struct {
    dec_config_t cfg;
    int          slot;
} slot_ctx_t;

static void pin_name(char* buf, size_t len, uint8_t pin) {
    if (pin == DEC_PIN_NONE)
        snprintf(buf, len, "-");
    else
        snprintf(buf, len, "D%d", pin);
}

static uint8_t pin_change(uint8_t pin, int delta, bool optional) {
    int v   = pin == DEC_PIN_NONE ? -1 : pin;
    v      += delta > 0 ? 1 : -1;
    int lo  = optional ? -1 : 0;
    if (v < lo) v = lo;
    if (v > LA_NUM_CHANNELS - 1) v = LA_NUM_CHANNELS - 1;
    return v < 0 ? DEC_PIN_NONE : (uint8_t)v;
}

static void slot_build(form_t* f);

static void slot_validate(form_t* f) {
    slot_ctx_t* c      = f->ctx;
    const char* reason = NULL;
    if (c->cfg.type == DEC_NONE) {
        snprintf(f->footer, sizeof(f->footer), "Slot unused");
        f->footer_col = COL_TEXT_DIM;
    } else if (dec_config_valid(&c->cfg, &reason)) {
        snprintf(f->footer, sizeof(f->footer), "OK");
        f->footer_col = COL_OK;
    } else {
        snprintf(f->footer, sizeof(f->footer), "%s", reason ? reason : "invalid configuration");
        f->footer_col = COL_ERR;
    }
}

static void slot_value(form_t* f, const form_item_t* it, char* buf, size_t len) {
    slot_ctx_t*        c        = f->ctx;
    dec_uart_cfg_t*    u        = &c->cfg.uart;
    dec_i2c_cfg_t*     i        = &c->cfg.i2c;
    dec_spi_cfg_t*     s        = &c->cfg.spi;
    static const char* parity[] = {"none", "even", "odd"};
    static const char* stops[]  = {"1", "1.5", "2"};
    switch (it->id) {
        case ID_TYPE:
            snprintf(buf, len, "%s", dec_type_names[c->cfg.type]);
            break;
        case ID_FMT: {
            uint8_t fmt = c->cfg.type == DEC_UART ? u->fmt : (c->cfg.type == DEC_I2C ? i->fmt : s->fmt);
            snprintf(buf, len, "%s", dec_fmt_names[fmt]);
            break;
        }
        case ID_U_RX:
            pin_name(buf, len, u->rx);
            break;
        case ID_U_BAUD:
            snprintf(buf, len, "%lu", (unsigned long)u->baud);
            break;
        case ID_U_BITS:
            snprintf(buf, len, "%d", u->data_bits);
            break;
        case ID_U_PAR:
            snprintf(buf, len, "%s", parity[u->parity % 3]);
            break;
        case ID_U_STOP:
            snprintf(buf, len, "%s", stops[u->stop_bits % 3]);
            break;
        case ID_U_ORDER:
            snprintf(buf, len, "%s", u->msb_first ? "MSB first" : "LSB first");
            break;
        case ID_U_INV:
            snprintf(buf, len, "%s", u->invert ? "yes (idle low)" : "no");
            break;
        case ID_I_SCL:
            pin_name(buf, len, i->scl);
            break;
        case ID_I_SDA:
            pin_name(buf, len, i->sda);
            break;
        case ID_S_CLK:
            pin_name(buf, len, s->clk);
            break;
        case ID_S_MOSI:
            pin_name(buf, len, s->mosi);
            break;
        case ID_S_MISO:
            pin_name(buf, len, s->miso);
            break;
        case ID_S_CS:
            pin_name(buf, len, s->cs);
            break;
        case ID_S_MODE:
            snprintf(buf, len, "%d (CPOL=%d CPHA=%d)", s->cpol * 2 + s->cpha, s->cpol, s->cpha);
            break;
        case ID_S_CSPOL:
            snprintf(buf, len, "%s", s->cs_active_high ? "active high" : "active low");
            break;
        case ID_S_BITS:
            snprintf(buf, len, "%d", s->word_bits);
            break;
        case ID_S_ORDER:
            snprintf(buf, len, "%s", s->msb_first ? "MSB first" : "LSB first");
            break;
        default:
            break;
    }
}

static void slot_change(form_t* f, const form_item_t* it, int delta) {
    slot_ctx_t*     c  = f->ctx;
    dec_uart_cfg_t* u  = &c->cfg.uart;
    dec_i2c_cfg_t*  i  = &c->cfg.i2c;
    dec_spi_cfg_t*  s  = &c->cfg.spi;
    int             d1 = delta > 0 ? 1 : -1;
    switch (it->id) {
        case ID_TYPE: {
            int t = step_clamp(c->cfg.type, d1, DEC_TYPE_COUNT);
            if (t != c->cfg.type) {
                dec_config_defaults(&c->cfg, t);
                slot_build(f);
            }
            break;
        }
        case ID_FMT: {
            uint8_t* fmt = c->cfg.type == DEC_UART ? &u->fmt : (c->cfg.type == DEC_I2C ? &i->fmt : &s->fmt);
            *fmt         = step_clamp(*fmt, d1, DEC_FMT_COUNT);
            break;
        }
        case ID_U_RX:
            u->rx = pin_change(u->rx, d1, false);
            break;
        case ID_U_BAUD: {
            // next preset above / below the current value
            uint32_t b = u->baud;
            if (d1 > 0) {
                for (size_t k = 0; k < NUM_BAUDS; k++) {
                    if (baud_presets[k] > b) {
                        u->baud = baud_presets[k];
                        break;
                    }
                }
            } else {
                for (int k = NUM_BAUDS - 1; k >= 0; k--) {
                    if (baud_presets[k] < b) {
                        u->baud = baud_presets[k];
                        break;
                    }
                }
            }
            break;
        }
        case ID_U_BITS:
            u->data_bits = step_clamp(u->data_bits - 5, d1, 5) + 5;
            break;
        case ID_U_PAR:
            u->parity = step_clamp(u->parity, d1, 3);
            break;
        case ID_U_STOP:
            u->stop_bits = step_clamp(u->stop_bits, d1, 3);
            break;
        case ID_U_ORDER:
            u->msb_first = !u->msb_first;
            break;
        case ID_U_INV:
            u->invert = !u->invert;
            break;
        case ID_I_SCL:
            i->scl = pin_change(i->scl, d1, false);
            break;
        case ID_I_SDA:
            i->sda = pin_change(i->sda, d1, false);
            break;
        case ID_S_CLK:
            s->clk = pin_change(s->clk, d1, false);
            break;
        case ID_S_MOSI:
            s->mosi = pin_change(s->mosi, d1, true);
            break;
        case ID_S_MISO:
            s->miso = pin_change(s->miso, d1, true);
            break;
        case ID_S_CS:
            s->cs = pin_change(s->cs, d1, true);
            break;
        case ID_S_MODE: {
            int m   = step_clamp(s->cpol * 2 + s->cpha, d1, 4);
            s->cpol = m >> 1;
            s->cpha = m & 1;
            break;
        }
        case ID_S_CSPOL:
            s->cs_active_high = !s->cs_active_high;
            break;
        case ID_S_BITS:
            s->word_bits = step_clamp(s->word_bits - 4, d1, 13) + 4;
            break;
        case ID_S_ORDER:
            s->msb_first = !s->msb_first;
            break;
        default:
            break;
    }
    slot_validate(f);
}

static form_result_t slot_enter(form_t* f, const form_item_t* it) {
    if (it->id == ID_U_BAUD) {
        f->edit_numeric = true;
        f->edit_max     = 8;
        return FORM_EDIT;
    }
    return FORM_STAY;
}

static void slot_commit(form_t* f, const form_item_t* it, const char* text) {
    slot_ctx_t* c = f->ctx;
    if (it->id == ID_U_BAUD) {
        unsigned long b = strtoul(text, NULL, 10);
        if (b >= 50 && b <= 50000000) c->cfg.uart.baud = b;
    }
    slot_validate(f);
}

static void slot_build(form_t* f) {
    slot_ctx_t* c = f->ctx;
    form_clear(f);
    form_add(f, FORM_VALUE, ID_TYPE, "Decoder");
    switch (c->cfg.type) {
        case DEC_UART:
            form_add(f, FORM_VALUE, ID_U_RX, "RX pin");
            form_add(f, FORM_VALUE, ID_U_BAUD, "Baud rate (Enter=type)");
            form_add(f, FORM_VALUE, ID_U_BITS, "Data bits");
            form_add(f, FORM_VALUE, ID_U_PAR, "Parity");
            form_add(f, FORM_VALUE, ID_U_STOP, "Stop bits");
            form_add(f, FORM_VALUE, ID_U_ORDER, "Bit order");
            form_add(f, FORM_VALUE, ID_U_INV, "Inverted");
            form_add(f, FORM_VALUE, ID_FMT, "Display as");
            break;
        case DEC_I2C:
            form_add(f, FORM_VALUE, ID_I_SCL, "SCL pin");
            form_add(f, FORM_VALUE, ID_I_SDA, "SDA pin");
            form_add(f, FORM_VALUE, ID_FMT, "Display as");
            break;
        case DEC_SPI:
            form_add(f, FORM_VALUE, ID_S_CLK, "CLK pin");
            form_add(f, FORM_VALUE, ID_S_MOSI, "MOSI pin");
            form_add(f, FORM_VALUE, ID_S_MISO, "MISO pin");
            form_add(f, FORM_VALUE, ID_S_CS, "CS pin");
            form_add(f, FORM_VALUE, ID_S_MODE, "Mode");
            form_add(f, FORM_VALUE, ID_S_CSPOL, "CS polarity");
            form_add(f, FORM_VALUE, ID_S_BITS, "Word size (bits)");
            form_add(f, FORM_VALUE, ID_S_ORDER, "Bit order");
            form_add(f, FORM_VALUE, ID_FMT, "Display as");
            break;
        default:
            break;
    }
    slot_validate(f);
}

// Edit one decoder slot; returns true if the configuration changed
static bool dlg_slot(int slot) {
    static form_t     f;
    static slot_ctx_t ctx;
    static char       title[32];
    memset(&f, 0, sizeof(f));
    ctx.cfg  = g_settings.dec[slot];
    ctx.slot = slot;
    snprintf(title, sizeof(title), "Decoder %d", slot + 1);
    f.title   = title;
    f.ctx     = &ctx;
    f.value   = slot_value;
    f.change  = slot_change;
    f.enter   = slot_enter;
    f.commit  = slot_commit;
    f.label_w = 330;
    f.hint    = "Left/Right change  Enter type baud  Esc done";
    slot_build(&f);
    form_run(&f);
    const char* reason = NULL;
    if (ctx.cfg.type != DEC_NONE && !dec_config_valid(&ctx.cfg, &reason)) {
        char msg[128];
        snprintf(msg, sizeof(msg), "Not saved: %s", reason ? reason : "invalid configuration");
        widget_message("Decoder", msg, COL_ERR);
        return false;
    }
    if (memcmp(&ctx.cfg, &g_settings.dec[slot], sizeof(ctx.cfg)) == 0) return false;
    g_settings.dec[slot] = ctx.cfg;
    return true;
}

static void decoders_value(form_t* f, const form_item_t* it, char* buf, size_t len) {
    if (it->id != ID_SLOT) return;
    int i = it->arg;
    if (g_settings.dec[i].type == DEC_NONE || !s_view.n) return;
    size_t count = 0;
    for (int r = 0; r < s_dec[i].nrows; r++) count += s_dec[i].rows[r].count;
    if (s_dec[i].errors)
        snprintf(buf, len, "%u (%lu err)", (unsigned)count, (unsigned long)s_dec[i].errors);
    else
        snprintf(buf, len, "%u", (unsigned)count);
}

static void decoders_build(form_t* f) {
    form_clear(f);
    for (int i = 0; i < LA_MAX_DECODERS; i++) {
        char desc[64], label[48];
        dec_describe(&g_settings.dec[i], desc, sizeof(desc));
        snprintf(label, sizeof(label), "%d: %s", i + 1, g_settings.dec[i].type == DEC_NONE ? "(empty)" : desc);
        form_item_t* it = form_add(f, FORM_ACTION, ID_SLOT, label);
        it->arg         = i;
    }
}

static bool s_dec_changed;

static form_result_t decoders_enter(form_t* f, const form_item_t* it) {
    if (it->id == ID_SLOT) {
        if (dlg_slot(it->arg)) s_dec_changed = true;
        decoders_build(f);
    }
    return FORM_STAY;
}

static bool decoders_key(form_t* f, const form_item_t* it, const bsp_input_event_t* ev) {
    if (it && it->id == ID_SLOT && ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_BACKSPACE)) {
        if (g_settings.dec[it->arg].type != DEC_NONE) {
            dec_config_defaults(&g_settings.dec[it->arg], DEC_NONE);
            s_dec_changed = true;
            decoders_build(f);
        }
        return true;
    }
    return false;
}

static void dlg_decoders(void) {
    static form_t f;
    memset(&f, 0, sizeof(f));
    f.title       = "Protocol decoders";
    f.value       = decoders_value;
    f.enter       = decoders_enter;
    f.key         = decoders_key;
    f.hint        = "Enter edit  Backspace clear  Esc close";
    s_dec_changed = false;
    decoders_build(&f);
    snprintf(f.footer, sizeof(f.footer), "Annotation counts are for the current capture");
    f.footer_col = COL_TEXT_DIM;
    widget_dim();
    form_run(&f);
    if (s_dec_changed) {
        la_settings_save();
        run_decoders();
    }
}

// ---------------------------------------------------------------------------------------------------------------
// F5: files

enum {
    ID_LOC = 200,
    ID_NAME,
    ID_SAVE,
    ID_FILES_HDR,
    ID_FILE,
    ID_STATUS,
};

#define MAX_FILES 60

static storage_entry_t s_files[MAX_FILES];
static int             s_nfiles;
static char            s_files_hdr[64];

static void format_size(char* buf, size_t len, uint64_t size) {
    if (size >= 1024 * 1024 * 1024ULL)
        snprintf(buf, len, "%.1f GB", size / (1024.0 * 1024 * 1024));
    else if (size >= 1024 * 1024)
        snprintf(buf, len, "%.1f MB", size / (1024.0 * 1024));
    else if (size >= 1024)
        snprintf(buf, len, "%.1f kB", size / 1024.0);
    else
        snprintf(buf, len, "%u B", (unsigned)size);
}

static void files_build(form_t* f) {
    form_clear(f);
    form_add(f, FORM_VALUE, ID_LOC, "Location");
    form_add(f, FORM_INFO, ID_STATUS, "");
    form_add(f, FORM_TEXT, ID_NAME, "File name");
    form_add(f, FORM_ACTION, ID_SAVE, "Save capture");
    la_location_t loc = g_settings.location;
    s_nfiles          = storage_available(loc) ? storage_list(loc, s_files, MAX_FILES) : 0;
    if (s_nfiles < 0) s_nfiles = 0;
    snprintf(s_files_hdr, sizeof(s_files_hdr), "Files in %s/%s (%d)", storage_root(loc), STORAGE_DIR_NAME, s_nfiles);
    form_add(f, FORM_HEADER, ID_FILES_HDR, s_files_hdr);
    for (int i = 0; i < s_nfiles; i++) {
        form_item_t* it = form_add(f, FORM_ACTION, ID_FILE, s_files[i].name);
        if (!it) break;
        it->arg = i;
    }
    if (s_nfiles == 0) form_add(f, FORM_INFO, 0, "  (no .sr files)");
}

static void files_value(form_t* f, const form_item_t* it, char* buf, size_t len) {
    switch (it->id) {
        case ID_LOC:
            snprintf(buf, len, "%s", storage_location_name(g_settings.location));
            break;
        case ID_STATUS:
            storage_status_text(g_settings.location, buf, len);
            break;
        case ID_NAME:
            snprintf(buf, len, "%s", s_filename);
            break;
        case ID_SAVE:
            if (s_view.n) {
                char sz[16];
                format_size(sz, sizeof(sz), s_view.n);
                snprintf(buf, len, "%s", sz);
            }
            break;
        case ID_FILE:
            format_size(buf, len, s_files[it->arg].size);
            break;
        default:
            break;
    }
}

typedef struct {
    const char* title;
    char        text[64];
    int64_t     last;
} progress_ctx_t;

static bool progress_cb(uint64_t done, uint64_t total, void* ctx) {
    progress_ctx_t* p   = ctx;
    int64_t         now = esp_timer_get_time();
    if (now - p->last > 150000 || done >= total) {
        p->last = now;
        widget_progress(p->title, p->text, total ? (float)done / total : 0);
    }
    return true;
}

static void make_path(char* out, size_t len, la_location_t loc, const char* name) {
    char dir[64];
    if (storage_capture_dir(loc, dir, sizeof(dir)) != ESP_OK) {
        out[0] = 0;
        return;
    }
    snprintf(out, len, "%s/%s", dir, name);
}

static void do_save(form_t* f) {
    la_location_t loc = g_settings.location;
    if (!s_view.n) {
        widget_message("Save", "Nothing to save: capture something first.", COL_WARN);
        return;
    }
    if (!storage_available(loc)) {
        widget_message("Save", "The selected storage is not available.", COL_ERR);
        return;
    }
    // Sanitize the name and make sure it ends in .sr
    char name[STORAGE_MAX_NAME];
    snprintf(name, sizeof(name), "%s", s_filename);
    for (char* p = name; *p; p++) {
        if (*p == '/' || *p == '\\' || *p == ':' || *p == '*' || *p == '?' || *p == '"' || *p == '<' || *p == '>' ||
            *p == '|') {
            *p = '_';
        }
    }
    size_t nl = strlen(name);
    if (nl == 0) {
        widget_message("Save", "Please enter a file name.", COL_WARN);
        return;
    }
    if (nl < 3 || strcasecmp(name + nl - 3, ".sr") != 0) {
        if (nl + 4 > sizeof(name)) name[sizeof(name) - 4] = 0;
        strcat(name, ".sr");
    }
    char path[STORAGE_MAX_NAME + 64];
    make_path(path, sizeof(path), loc, name);
    if (!path[0]) {
        widget_message("Save", "Could not create the capture directory.", COL_ERR);
        return;
    }
    struct stat st;
    if (stat(path, &st) == 0) {
        char q[128];
        snprintf(q, sizeof(q), "%s already exists. Overwrite it?", name);
        if (!widget_confirm("Save", q)) return;
    }
    uint64_t total = 0, free_bytes = 0;
    if (storage_free_space(loc, &total, &free_bytes) == ESP_OK && free_bytes < s_view.n + 64 * 1024) {
        char msg[128], need[16], have[16];
        format_size(need, sizeof(need), s_view.n + 64 * 1024);
        format_size(have, sizeof(have), free_bytes);
        snprintf(msg, sizeof(msg), "Not enough free space: need %s, have %s.", need, have);
        widget_message("Save", msg, COL_ERR);
        return;
    }

    srzip_meta_t meta = {.samplerate = s_view.rate, .trigger = s_view.trigger};
    char         names[LA_NUM_CHANNELS][20];
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        if (s_view.ch_label[ch][0])
            snprintf(names[ch], sizeof(names[ch]), "D%d_%s", ch, s_view.ch_label[ch]);
        else
            snprintf(names[ch], sizeof(names[ch]), "D%d", ch);
        meta.channel_names[ch] = names[ch];
    }
    progress_ctx_t pc = {.title = "Saving"};
    snprintf(pc.text, sizeof(pc.text), "%s", name);
    int64_t     t0  = esp_timer_get_time();
    srzip_err_t err = srzip_write(path, s_view.data, s_view.n, &meta, progress_cb, &pc);
    int64_t     dt  = esp_timer_get_time() - t0;
    if (err != SRZIP_OK) {
        char msg[128];
        snprintf(msg, sizeof(msg), "Saving %s failed: %s", name, srzip_strerror(err));
        widget_message("Save", msg, COL_ERR);
    } else {
        ESP_LOGI(TAG, "Saved %s (%u bytes) in %lld ms", path, (unsigned)s_view.n, dt / 1000);
        snprintf(s_source, sizeof(s_source), "%s", name);
        s_unsaved = false;
        snprintf(f->footer, sizeof(f->footer), "Saved %s (%.1f s)", name, dt / 1e6);
        f->footer_col = COL_OK;
        storage_next_filename(loc, s_filename, sizeof(s_filename));
    }
    files_build(f);
}

static bool do_load(form_t* f, int idx) {
    la_location_t loc  = g_settings.location;
    const char*   name = s_files[idx].name;
    if (s_unsaved && s_view.n) {
        if (!widget_confirm("Load", "The current capture has not been saved. Load anyway?")) return false;
    }
    char path[STORAGE_MAX_NAME + 64];
    make_path(path, sizeof(path), loc, name);
    size_t   cap = 0;
    uint8_t* buf = capture_get_load_buffer(&cap);
    if (!buf) {
        widget_message("Load", "No buffer available (capture running?)", COL_ERR);
        return false;
    }
    drop_data();
    progress_ctx_t pc = {.title = "Loading"};
    snprintf(pc.text, sizeof(pc.text), "%s", name);
    srzip_info_t info;
    srzip_err_t  err = srzip_read(path, buf, cap, &info, progress_cb, &pc);
    if (err != SRZIP_OK || info.samplerate == 0 || info.n == 0) {
        capture_set_loaded(0, 0, -1);
        set_file_names(NULL);
        data_changed();
        char msg[128];
        snprintf(msg, sizeof(msg), "Loading %s failed: %s", name,
                 err != SRZIP_OK ? srzip_strerror(err) : (info.n == 0 ? "no samples" : "no sample rate"));
        widget_message("Load", msg, COL_ERR);
        return false;
    }
    capture_set_loaded(info.n, info.samplerate, info.trigger);
    snprintf(s_source, sizeof(s_source), "%s", name);
    s_unsaved = false;
    set_file_names(&info);
    data_changed();
    if (info.n < info.total) {
        set_msg(COL_WARN, "Loaded %s: truncated to %u of %u samples", name, (unsigned)info.n, (unsigned)info.total);
    } else {
        char c[16];
        la_format_count(c, sizeof(c), info.n);
        set_msg(COL_OK, "Loaded %s (%s samples)", name, c);
    }
    return true;
}

static void files_change(form_t* f, const form_item_t* it, int delta) {
    if (it->id == ID_LOC) {
        // only two locations: Left and Right both switch to the other one
        g_settings.location = (g_settings.location + 1) % LA_LOC_COUNT;
        storage_next_filename(g_settings.location, s_filename, sizeof(s_filename));
        f->footer[0] = 0;
        files_build(f);
    }
}

static void files_commit(form_t* f, const form_item_t* it, const char* text) {
    if (it->id == ID_NAME) snprintf(s_filename, sizeof(s_filename), "%s", text);
}

static form_result_t files_enter(form_t* f, const form_item_t* it) {
    switch (it->id) {
        case ID_NAME:
            f->edit_numeric = false;
            f->edit_max     = 48;
            return FORM_EDIT;
        case ID_SAVE:
            do_save(f);
            return FORM_STAY;
        case ID_FILE:
            if (do_load(f, it->arg)) return FORM_CLOSE;
            files_build(f);
            return FORM_STAY;
        default:
            return FORM_STAY;
    }
}

static bool files_key(form_t* f, const form_item_t* it, const bsp_input_event_t* ev) {
    if (ev->type == INPUT_EVENT_TYPE_ACTION) {
        files_build(f);  // SD card inserted/removed
        return true;
    }
    if (it && it->id == ID_FILE && ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_BACKSPACE)) {
        char q[128];
        snprintf(q, sizeof(q), "Delete %s?", s_files[it->arg].name);
        if (widget_confirm("Delete", q)) {
            char path[STORAGE_MAX_NAME + 64];
            make_path(path, sizeof(path), g_settings.location, s_files[it->arg].name);
            if (unlink(path) == 0) {
                snprintf(f->footer, sizeof(f->footer), "Deleted %s", s_files[it->arg].name);
                f->footer_col = COL_OK;
            } else {
                snprintf(f->footer, sizeof(f->footer), "Could not delete %s", s_files[it->arg].name);
                f->footer_col = COL_ERR;
            }
            int sel = f->sel;
            files_build(f);
            f->sel = sel;
        }
        return true;
    }
    return false;
}

static void dlg_files(void) {
    static form_t f;
    memset(&f, 0, sizeof(f));
    f.title   = "Files (sigrok .sr, opens in PulseView)";
    f.value   = files_value;
    f.change  = files_change;
    f.enter   = files_enter;
    f.commit  = files_commit;
    f.key     = files_key;
    f.label_w = 160;
    f.hint    = "Enter save/load/edit  Backspace delete  Esc close";
    if (!storage_available(g_settings.location)) {
        // fall back to the other location if the selected one is missing
        la_location_t other = g_settings.location == LA_LOC_SD ? LA_LOC_INT : LA_LOC_SD;
        if (storage_available(other)) g_settings.location = other;
    }
    if (!s_filename[0] || !s_unsaved) storage_next_filename(g_settings.location, s_filename, sizeof(s_filename));
    files_build(&f);
    form_select(&f, s_view.n && s_unsaved ? ID_SAVE : ID_LOC);
    widget_dim();
    form_run(&f);
    la_settings_save();
}

// ---------------------------------------------------------------------------------------------------------------
// F6: tools

enum {
    ID_GEN = 300,
    ID_GEN_SQ,
    ID_GEN_INFO,
    ID_SYS_VERSION,
    ID_SYS_PSRAM,
    ID_SYS_BUFFER,
    ID_SYS_PINS,
    ID_DEFAULTS,
};

static void tools_value(form_t* f, const form_item_t* it, char* buf, size_t len) {
    switch (it->id) {
        case ID_GEN:
            snprintf(buf, len, "%s", siggen_is_running() ? "ON" : "off");
            break;
        case ID_GEN_SQ:
            snprintf(buf, len, "%s", siggen_square_labels[g_settings.gen_sq_idx]);
            break;
        case ID_SYS_VERSION:
            snprintf(buf, len, "%s", LA_APP_VERSION);
            break;
        case ID_SYS_PSRAM: {
            char a[16];
            format_size(a, sizeof(a), heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            snprintf(buf, len, "%s free", a);
            break;
        }
        case ID_SYS_BUFFER: {
            char a[16];
            la_format_count(a, sizeof(a), capture_max_depth());
            snprintf(buf, len, "%s samples max", a);
            break;
        }
        case ID_SYS_PINS: {
            size_t o = 0;
            for (int ch = 0; ch < LA_NUM_CHANNELS && o < len; ch++) {
                o += snprintf(buf + o, len - o, "%s%d", ch ? " " : "", capture_channel_gpio(ch));
            }
            break;
        }
        default:
            break;
    }
}

static void tools_change(form_t* f, const form_item_t* it, int delta) {
    if (it->id == ID_GEN) {
        if (siggen_is_running()) {
            siggen_stop();
            snprintf(f->footer, sizeof(f->footer), "Signal generator stopped, pins are inputs again");
            f->footer_col = COL_OK;
        } else {
            if (!widget_confirm("Signal generator",
                                "The generator drives D1-D7 as outputs (D0 stays an input). Disconnect anything "
                                "that drives these pins first. Start it?")) {
                return;
            }
            esp_err_t res = siggen_start(g_settings.gen_sq_idx);
            if (res == ESP_OK) {
                snprintf(f->footer, sizeof(f->footer), "Generator running");
                f->footer_col = COL_WARN;
            } else {
                snprintf(f->footer, sizeof(f->footer), "Generator failed: %s", esp_err_to_name(res));
                f->footer_col = COL_ERR;
            }
        }
    } else if (it->id == ID_GEN_SQ) {
        g_settings.gen_sq_idx = step_clamp(g_settings.gen_sq_idx, delta > 0 ? 1 : -1, siggen_num_square_freqs);
        if (siggen_is_running()) {
            siggen_stop();
            siggen_start(g_settings.gen_sq_idx);
        }
    }
}

static form_result_t tools_enter(form_t* f, const form_item_t* it) {
    if (it->id == ID_GEN) {
        tools_change(f, it, 1);
    } else if (it->id == ID_DEFAULTS) {
        if (widget_confirm("Settings", "Reset all settings (capture, decoders, generator) to the defaults?")) {
            la_settings_defaults(&g_settings);
            la_settings_save();
            s_dec_changed = true;
            snprintf(f->footer, sizeof(f->footer), "Settings reset");
            f->footer_col = COL_OK;
        }
    }
    return FORM_STAY;
}

// The signal generator is a debug function: it is only listed when the dialog is opened with FN+F6, or while it
// runs (so it can always be stopped)
static void dlg_tools(bool debug) {
    static form_t f;
    bool          gen = debug || siggen_is_running();
    memset(&f, 0, sizeof(f));
    f.title       = "Tools";
    f.hint        = gen ? "Left/Right change  Enter toggle  Esc close" : "Enter select  Esc close";
    f.value       = tools_value;
    f.change      = tools_change;
    f.enter       = tools_enter;
    f.label_w     = 300;
    s_dec_changed = false;
    if (gen) {
        form_add(&f, FORM_HEADER, 0, "Signal generator (self test)");
        form_add(&f, FORM_VALUE, ID_GEN, "Generator");
        form_add(&f, FORM_VALUE, ID_GEN_SQ, "Square wave on D7");
        form_add(&f, FORM_INFO, 0, "D1 UART 115200   D2 CLK D3 MOSI D6 CS: SPI");
        form_add(&f, FORM_INFO, 0, "D5 SCL D4 SDA: I2C   D0 not driven");
    }
    form_add(&f, FORM_HEADER, 0, "System");
    form_add(&f, FORM_INFO, ID_SYS_VERSION, "Version");
    form_add(&f, FORM_INFO, ID_SYS_PSRAM, "PSRAM");
    form_add(&f, FORM_INFO, ID_SYS_BUFFER, "Capture buffer");
    form_add(&f, FORM_INFO, ID_SYS_PINS, "GPIOs of D0-D7");
    form_add(&f, FORM_ACTION, ID_DEFAULTS, "Reset settings to defaults");
    widget_dim();
    form_run(&f);
    la_settings_save();
    if (s_dec_changed) run_decoders();
}

// ---------------------------------------------------------------------------------------------------------------
// Main loop

static void handle_key(const bsp_input_event_t* ev) {
    char c     = ev_char(ev);
    bool shift = ev_shift(ev);
    int  nrows = view_num_rows(&s_view);

    if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_F2) || c == ' ') {
        start_capture();
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_F3)) {
        if (dlg_capture()) {
            redraw();
            start_capture();
        }
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_F4)) {
        dlg_decoders();
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_F5)) {
        dlg_files();
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_F6)) {
        dlg_tools(ev_fn(ev));
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_LEFT)) {
        view_pan(&s_view, shift ? -PLOT_W * 0.9 : -PLOT_W / 10.0);
        s_measure_valid = false;
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_RIGHT)) {
        view_pan(&s_view, shift ? PLOT_W * 0.9 : PLOT_W / 10.0);
        s_measure_valid = false;
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_UP)) {
        if (s_view.sel > 0) s_view.sel--;
        s_measure_valid = false;
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_DOWN)) {
        if (s_view.sel < nrows - 1) s_view.sel++;
        s_measure_valid = false;
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_PGUP)) {
        view_zoom(&s_view, 2);
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_PGDN)) {
        view_zoom(&s_view, 0.5);
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_HOME)) {
        view_center_on(&s_view, 0);
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_END)) {
        view_center_on(&s_view, (double)s_view.n);
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_RETURN)) {
        if (s_view.sel >= LA_NUM_CHANNELS)
            dlg_annotations();
        else
            measure();
    } else if (c == '+' || c == '=') {
        view_zoom(&s_view, 2);
    } else if (c == '-' || c == '_') {
        view_zoom(&s_view, 0.5);
    } else if (c == '0') {
        view_fit(&s_view);
    } else if (c == 't' || c == 'T') {
        if (s_view.trigger >= 0)
            view_center_on(&s_view, (double)s_view.trigger);
        else
            set_msg(COL_TEXT_DIM, "No trigger in this capture");
    } else if (c == ',' || c == '<') {
        jump_edge(-1);
    } else if (c == '.' || c == '>') {
        jump_edge(1);
    } else if (c == 'a' || c == 'A') {
        if (s_view.n) s_view.cur_a = center_index();
    } else if (c == 'b' || c == 'B') {
        if (s_view.n) s_view.cur_b = center_index();
    } else if (c == 'x' || c == 'X') {
        s_view.cur_a = s_view.cur_b = -1;
    } else if (c == 'z' || c == 'Z') {
        if (s_view.cur_a >= 0 && s_view.cur_b >= 0 && s_view.cur_a != s_view.cur_b) {
            int64_t lo = s_view.cur_a < s_view.cur_b ? s_view.cur_a : s_view.cur_b;
            int64_t hi = s_view.cur_a < s_view.cur_b ? s_view.cur_b : s_view.cur_a;
            s_view.spp = (double)(hi - lo) * 1.2 / PLOT_W;
            view_clamp(&s_view);
            view_center_on(&s_view, (lo + hi) / 2.0);
        } else {
            set_msg(COL_TEXT_DIM, "Set cursors A and B first (keys a and b)");
        }
    } else if (c == 'm' || c == 'M') {
        measure();
    } else if (c == 'l' || c == 'L') {
        dlg_annotations();
    } else if (c == 'h' || c == 'H' || c == '?') {
        dlg_help();
    }
}

void ui_run(void) {
    console_add_command("perf", "last UI frame timing", cmd_perf);
    load_key_icons();
    memset(&s_view, 0, sizeof(s_view));
    s_view.trigger = -1;
    s_view.cur_a   = -1;
    s_view.cur_b   = -1;
    s_view.spp     = 1;
    update_channel_labels();
    data_changed();  // shows a loaded/previous result if there is one
    redraw();

    bsp_input_event_t ev;
    for (;;) {
        if (widget_get_event(&ev, 500)) {
            handle_key(&ev);
            // Coalesce key repeats: handle everything that is already queued before redrawing
            while (widget_get_event(&ev, 0)) handle_key(&ev);
        }
        redraw();
    }
}
