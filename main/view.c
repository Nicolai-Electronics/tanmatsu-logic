// Waveform + annotation renderer and zoom/pan model
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "view.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pax_fonts.h"
#include "pax_text.h"

#define MIN_SPP 0.02  // 50 pixels per sample at most

// Annotation fill colours per kind (text is drawn in black)
static const uint32_t ann_colors[ANN_KIND_COUNT] = {
    0xFF7FD3FF,  // DATA
    0xFFFFD36B,  // ADDR
    0xFF8CF0A8,  // START
    0xFF8CF0A8,  // STOP
    0xFF9FE07A,  // ACK
    0xFFFFA070,  // NACK
    0xFFFF5A5A,  // ERROR
};

// ---------------------------------------------------------------------------------------------------------------
// Drawing helpers

static int s_char_w = 0;

int char_width(void) {
    if (!s_char_w) {
        pax_vec2f sz = pax_text_size(FONT, FONT_SIZE, "0");
        s_char_w     = (int)sz.x;
        if (s_char_w <= 0) s_char_w = 14;
    }
    return s_char_w;
}

int text_width(const char* text) {
    return (int)strlen(text) * char_width();
}

void draw_text(pax_buf_t* fb, uint32_t col, int x, int y, const char* text) {
    pax_draw_text(fb, col, FONT, FONT_SIZE, x, y, text);
}

void draw_text_small(pax_buf_t* fb, uint32_t col, int x, int y, const char* text) {
    pax_draw_text(fb, col, FONT, FONT_SMALL, x, y, text);
}

void draw_hline(pax_buf_t* fb, uint32_t col, int x0, int x1, int y, int thick) {
    if (x1 < x0) return;
    pax_simple_rect(fb, col, x0, y, x1 - x0 + 1, thick);
}

void draw_vline(pax_buf_t* fb, uint32_t col, int x, int y0, int y1) {
    if (y1 < y0) {
        int t = y0;
        y0    = y1;
        y1    = t;
    }
    pax_simple_rect(fb, col, x, y0, 1, y1 - y0 + 1);
}

// Draw text clipped to a maximum width (in characters), with "~" marking truncation
static void draw_text_fit(pax_buf_t* fb, uint32_t col, int x, int y, const char* text, int max_w) {
    int  cw    = char_width();
    int  max_c = max_w / cw;
    char buf[32];
    if (max_c <= 0) return;
    size_t len = strlen(text);
    if ((int)len <= max_c) {
        draw_text(fb, col, x, y, text);
        return;
    }
    if (max_c >= (int)sizeof(buf)) max_c = sizeof(buf) - 1;
    memcpy(buf, text, max_c);
    buf[max_c] = 0;
    if (max_c >= 2) buf[max_c - 1] = '~';
    draw_text(fb, col, x, y, buf);
}

// ---------------------------------------------------------------------------------------------------------------
// Model

int view_num_rows(const view_t* v) {
    return LA_NUM_CHANNELS + v->ndec_rows;
}

int view_layout(const view_t* v, view_row_t* rows) {
    int ch_h = (ROWS_H - v->ndec_rows * DEC_ROW_H) / LA_NUM_CHANNELS;
    if (ch_h > 46) ch_h = 46;
    if (ch_h < 20) ch_h = 20;
    int y = ROWS_Y;
    int n = 0;
    for (int i = 0; i < LA_NUM_CHANNELS; i++, n++) {
        rows[n]  = (view_row_t){.y = y, .h = ch_h, .is_channel = true, .index = i};
        y       += ch_h;
    }
    for (int i = 0; i < v->ndec_rows; i++, n++) {
        rows[n]  = (view_row_t){.y = y, .h = DEC_ROW_H, .is_channel = false, .index = i};
        y       += DEC_ROW_H;
    }
    return n;
}

void view_clamp(view_t* v) {
    double max_spp = v->n > 0 ? (double)v->n / PLOT_W * 1.25 : 1.0;
    if (max_spp < MIN_SPP) max_spp = MIN_SPP;
    if (v->spp > max_spp) v->spp = max_spp;
    if (v->spp < MIN_SPP) v->spp = MIN_SPP;
    double span      = v->spp * PLOT_W;
    // Allow the centre line to reach both ends of the capture
    double min_start = -span / 2;
    double max_start = (double)v->n - span / 2;
    if (v->start < min_start) v->start = min_start;
    if (v->start > max_start) v->start = max_start;
}

void view_fit(view_t* v) {
    v->spp   = v->n > 0 ? (double)v->n / PLOT_W : 1.0;
    v->start = 0;
    view_clamp(v);
}

double view_center_sample(const view_t* v) {
    return v->start + v->spp * (PLOT_W / 2);
}

void view_center_on(view_t* v, double sample) {
    v->start = sample - v->spp * (PLOT_W / 2);
    view_clamp(v);
}

void view_zoom(view_t* v, double factor) {
    double c  = view_center_sample(v);
    v->spp   /= factor;
    view_clamp(v);
    view_center_on(v, c);
}

void view_pan(view_t* v, double pixels) {
    v->start += pixels * v->spp;
    view_clamp(v);
}

double view_sample_time(const view_t* v, double sample) {
    double ref = v->trigger >= 0 ? (double)v->trigger : 0.0;
    return v->rate ? (sample - ref) / v->rate : 0.0;
}

// ---------------------------------------------------------------------------------------------------------------
// Ruler

static double nice_step(double min_step) {
    double p = pow(10, floor(log10(min_step)));
    if (min_step <= p) return p;
    if (min_step <= 2 * p) return 2 * p;
    if (min_step <= 5 * p) return 5 * p;
    return 10 * p;
}

static void draw_ruler(pax_buf_t* fb, const view_t* v) {
    pax_simple_rect(fb, COL_BAR_DARK, 0, TOPBAR_H, SCREEN_W, RULER_H);
    if (!v->rate || v->n == 0) return;
    double tpp   = v->spp / v->rate;  // seconds per pixel
    double step  = nice_step(tpp * 130);
    double t0    = view_sample_time(v, v->start);
    double t1    = view_sample_time(v, v->start + v->spp * PLOT_W);
    double first = ceil(t0 / step) * step;
    for (double t = first; t <= t1; t += step) {
        int x = PLOT_X + (int)lround((t - t0) / tpp);
        if (x < PLOT_X || x >= SCREEN_W) continue;
        draw_vline(fb, COL_TEXT_DIM, x, TOPBAR_H + RULER_H - 6, TOPBAR_H + RULER_H - 1);
        // grid line through the rows
        pax_simple_rect(fb, COL_GRID, x, ROWS_Y, 1, ROWS_H);
        char label[24];
        la_format_time(label, sizeof(label), fabs(t) < step / 1000 ? 0.0 : t);
        int w = text_width(label);
        if (x + 3 + w < SCREEN_W) draw_text(fb, COL_TEXT_DIM, x + 3, TOPBAR_H + 1, label);
    }
    // minor ticks
    double minor = step / 5;
    first        = ceil(t0 / minor) * minor;
    for (double t = first; t <= t1; t += minor) {
        int x = PLOT_X + (int)lround((t - t0) / tpp);
        if (x < PLOT_X || x >= SCREEN_W) continue;
        draw_vline(fb, COL_TEXT_DIM, x, TOPBAR_H + RULER_H - 3, TOPBAR_H + RULER_H - 1);
    }
}

// Samples-to-x for markers; returns false if off-screen
static bool sample_x(const view_t* v, double sample, int* x) {
    double px = (sample - v->start) / v->spp;
    if (px < 0 || px >= PLOT_W) return false;
    *x = PLOT_X + (int)px;
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Waveforms

typedef struct {
    int y_hi, y_lo;
} wave_geom_t;

// Draw the 8 channels from per-column OR/AND values
static void draw_columns(pax_buf_t* fb, const view_row_t* rows, const uint8_t* col_or, const uint8_t* col_and,
                         int ncols, int x_off, const bool* valid) {
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        const view_row_t* r     = &rows[ch];
        int               y_hi  = r->y + 4;
        int               y_lo  = r->y + r->h - 5;
        uint32_t          col   = la_channel_colors[ch];
        uint8_t           bit   = 1 << ch;
        int               run_x = -1;  // start of current run
        int               run_s = -1;  // 0 low, 1 high, 2 toggling
        int               prev  = -1;
        for (int x = 0; x <= ncols; x++) {
            int s = -1;
            if (x < ncols && valid[x]) {
                if (col_and[x] & bit)
                    s = 1;
                else if (!(col_or[x] & bit))
                    s = 0;
                else
                    s = 2;
            }
            if (s != run_s) {
                // flush the previous run
                if (run_s == 0)
                    draw_hline(fb, col, x_off + run_x, x_off + x - 1, y_lo, 2);
                else if (run_s == 1)
                    draw_hline(fb, col, x_off + run_x, x_off + x - 1, y_hi, 2);
                else if (run_s == 2)
                    pax_simple_rect(fb, col, x_off + run_x, y_hi, x - run_x, y_lo - y_hi + 2);
                // transition edge between two stable levels
                if (prev >= 0 && s >= 0 && prev != 2 && s != 2 && prev != s) {
                    draw_vline(fb, col, x_off + x, y_hi, y_lo + 1);
                }
                run_s = s;
                run_x = x;
            }
            if (s >= 0) prev = s;
        }
    }
}

static uint8_t s_col_or[PLOT_W];
static uint8_t s_col_and[PLOT_W];
static bool    s_col_valid[PLOT_W];

static void draw_waves(pax_buf_t* fb, const view_t* v, const view_row_t* rows) {
    if (!v->data || v->n == 0) return;
    for (int x = 0; x < PLOT_W; x++) {
        double a = v->start + x * v->spp;
        double b = a + v->spp;
        if (b <= 0 || a >= (double)v->n) {
            s_col_valid[x] = false;
            continue;
        }
        size_t ia = a < 0 ? 0 : (size_t)a;
        size_t ib = b > (double)v->n ? v->n : (size_t)b;
        if (ib <= ia) ib = ia + 1;
        if (ib > v->n) {
            s_col_valid[x] = false;
            continue;
        }
        if (v->sum && v->sum->n == v->n) {
            summary_range(v->sum, ia, ib, &s_col_or[x], &s_col_and[x]);
        } else {
            uint8_t o = 0, n = 0xFF;
            for (size_t i = ia; i < ib; i++) {
                o |= v->data[i];
                n &= v->data[i];
            }
            s_col_or[x]  = o;
            s_col_and[x] = n;
        }
        s_col_valid[x] = true;
    }
    // When zoomed in, a column covers part of a sample; if an edge falls inside the column the reduction above
    // already shows it as a step at the right pixel.
    draw_columns(fb, rows, s_col_or, s_col_and, PLOT_W, PLOT_X, s_col_valid);

    // Sample point markers when strongly zoomed in
    if (v->spp < 0.125) {
        double first = ceil(v->start);
        for (double s = first; s < v->start + v->spp * PLOT_W; s += 1) {
            int x;
            if (sample_x(v, s, &x)) draw_vline(fb, COL_TEXT_DIM, x, TOPBAR_H + RULER_H - 2, TOPBAR_H + RULER_H - 1);
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Annotations

static void draw_annotation_row(pax_buf_t* fb, const view_t* v, const view_row_t* r, const dec_row_t* row) {
    if (!row || row->count == 0) return;
    double left          = v->start < 0 ? 0 : v->start;
    double right         = v->start + v->spp * PLOT_W;
    size_t i             = dec_row_find(row, (uint32_t)left);
    int    y0            = r->y + 2;
    int    h             = r->h - 4;
    int    cw            = char_width();
    int    last_marker_x = -1;
    while (i < row->count) {
        const dec_ann_t* a = &row->items[i];
        if ((double)a->start >= right) break;
        double fx0 = (a->start - v->start) / v->spp;
        double fx1 = (a->end - v->start) / v->spp;
        if (fx0 < 0) fx0 = 0;
        if (fx1 > PLOT_W) fx1 = PLOT_W;
        int x0 = (int)fx0;
        int x1 = (int)fx1;
        if (x1 - x0 < 3) {
            // Too small to draw as a box: one marker column, then skip past this pixel
            if (x0 != last_marker_x) {
                pax_simple_rect(fb, ann_colors[a->kind], PLOT_X + x0, y0 + 2, 1, h - 4);
                last_marker_x = x0;
            }
            double next = v->start + (x0 + 1) * v->spp;
            size_t j    = dec_row_find(row, (uint32_t)(next < 0 ? 0 : next));
            i           = j > i ? j : i + 1;
            continue;
        }
        uint32_t col   = ann_colors[a->kind];
        int      bx0   = PLOT_X + x0 + 1;
        int      bw    = x1 - x0 - 1;
        // body with slanted ends (hexagon-ish)
        int      slant = bw > 10 ? 3 : 0;
        pax_simple_rect(fb, col, bx0 + slant, y0, bw - 2 * slant, h);
        if (slant) {
            pax_simple_tri(fb, col, bx0 + slant, y0, bx0 + slant, y0 + h, bx0, y0 + h / 2.0f);
            pax_simple_tri(fb, col, bx0 + bw - slant, y0, bx0 + bw - slant, y0 + h, bx0 + bw, y0 + h / 2.0f);
        }
        int avail = bw - 2 * slant - 2;
        if (avail >= cw) {
            int tw = text_width(a->text);
            int tx = bx0 + slant + 1 + (tw < avail ? (avail - tw) / 2 : 0);
            draw_text_fit(fb, 0xFF000000, tx, y0 + (h - FONT_SIZE) / 2 + 1, a->text, avail);
        }
        i++;
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Full frame

static void draw_labels(pax_buf_t* fb, const view_t* v, const view_row_t* rows, int nrows) {
    for (int i = 0; i < nrows; i++) {
        const view_row_t* r   = &rows[i];
        bool              sel = (i == v->sel);
        pax_simple_rect(fb, sel ? COL_BG_SEL : (i & 1 ? COL_BAR : COL_BAR_DARK), 0, r->y, LABEL_W, r->h);
        int ty = r->y + (r->h - FONT_SIZE) / 2;
        if (r->is_channel) {
            pax_simple_rect(fb, la_channel_colors[r->index], 0, r->y + 1, 4, r->h - 2);
            char label[16];
            if (v->ch_label[r->index][0]) {
                snprintf(label, sizeof(label), "D%d %s", r->index, v->ch_label[r->index]);
            } else {
                snprintf(label, sizeof(label), "D%d", r->index);
            }
            draw_text_fit(fb, sel ? COL_TEXT : la_channel_colors[r->index], 8, ty, label, LABEL_W - 10);
        } else {
            const view_dec_row_t* d = &v->dec_rows[r->index];
            pax_simple_rect(fb, COL_ACCENT, 0, r->y + 1, 4, r->h - 2);
            char label[24];
            snprintf(label, sizeof(label), "%d %s", d->dec_idx + 1, d->row ? d->row->name : "?");
            draw_text_fit(fb, sel ? COL_TEXT : COL_TEXT_DIM, 8, r->y + (r->h - FONT_SIZE) / 2, label, LABEL_W - 10);
        }
    }
}

void view_draw(pax_buf_t* fb, const view_t* v) {
    view_row_t rows[MAX_VIEW_ROWS];
    int        nrows = view_layout(v, rows);

    // Backgrounds
    pax_simple_rect(fb, COL_BG, 0, ROWS_Y, SCREEN_W, ROWS_H);
    for (int i = 0; i < nrows; i++) {
        if (i == v->sel) {
            pax_simple_rect(fb, 0xFF151F29, PLOT_X, rows[i].y, PLOT_W, rows[i].h);
        } else if (i & 1) {
            pax_simple_rect(fb, COL_BG_ALT, PLOT_X, rows[i].y, PLOT_W, rows[i].h);
        }
    }
    // Area outside of the capture
    if (v->n > 0) {
        double xs = (0 - v->start) / v->spp;
        double xe = ((double)v->n - v->start) / v->spp;
        if (xs > 0) pax_simple_rect(fb, 0xFF080A0C, PLOT_X, ROWS_Y, xs > PLOT_W ? PLOT_W : xs, ROWS_H);
        if (xe < PLOT_W) {
            int x = xe < 0 ? 0 : (int)xe;
            pax_simple_rect(fb, 0xFF080A0C, PLOT_X + x, ROWS_Y, PLOT_W - x, ROWS_H);
        }
    }

    draw_ruler(fb, v);
    draw_labels(fb, v, rows, nrows);

    if (!v->data || v->n == 0) {
        draw_text(fb, COL_TEXT_DIM, PLOT_X + 40, ROWS_Y + ROWS_H / 2 - 30, "No capture yet.");
        draw_text(fb, COL_TEXT_DIM, PLOT_X + 40, ROWS_Y + ROWS_H / 2, "Press F2 or Space to capture, F3 for settings.");
        return;
    }

    draw_waves(fb, v, rows);
    for (int i = LA_NUM_CHANNELS; i < nrows; i++) {
        draw_annotation_row(fb, v, &rows[i], v->dec_rows[rows[i].index].row);
    }

    // Trigger marker
    int x;
    if (v->trigger >= 0 && sample_x(v, (double)v->trigger, &x)) {
        pax_simple_rect(fb, COL_TRIGGER, x, ROWS_Y, 1, ROWS_H);
        pax_simple_tri(fb, COL_TRIGGER, x - 6, TOPBAR_H + RULER_H - 9, x + 6, TOPBAR_H + RULER_H - 9, x,
                       TOPBAR_H + RULER_H - 1);
    }
    // Cursors
    if (v->cur_a >= 0 && sample_x(v, (double)v->cur_a, &x)) {
        pax_simple_rect(fb, COL_CURSOR_A, x, ROWS_Y, 1, ROWS_H);
        draw_text(fb, COL_CURSOR_A, x + 2, ROWS_Y + ROWS_H - FONT_SIZE - 1, "A");
    }
    if (v->cur_b >= 0 && sample_x(v, (double)v->cur_b, &x)) {
        pax_simple_rect(fb, COL_CURSOR_B, x, ROWS_Y, 1, ROWS_H);
        draw_text(fb, COL_CURSOR_B, x + 2, ROWS_Y + ROWS_H - FONT_SIZE - 1, "B");
    }
    // Centre line (dashed)
    int cx = PLOT_X + PLOT_W / 2;
    for (int y = ROWS_Y; y < ROWS_Y + ROWS_H; y += 8) {
        pax_simple_rect(fb, COL_CENTER, cx, y, 1, 4);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Live view

void view_draw_live(pax_buf_t* fb, const view_t* v, const uint8_t* ring, uint32_t ring_size, uint64_t total,
                    uint64_t window, uint8_t levels) {
    view_row_t rows[MAX_VIEW_ROWS];
    view_t     lv = *v;
    lv.ndec_rows  = 0;
    lv.sel        = -1;
    int nrows     = view_layout(&lv, rows);

    pax_simple_rect(fb, COL_BG, 0, ROWS_Y, SCREEN_W, ROWS_H);
    for (int i = 1; i < nrows; i += 2) {
        pax_simple_rect(fb, COL_BG_ALT, PLOT_X, rows[i].y, PLOT_W, rows[i].h);
    }
    draw_labels(fb, &lv, rows, nrows);
    // Live pin levels next to the labels
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        bool hi = levels & (1 << ch);
        int  y  = rows[ch].y + rows[ch].h / 2;
        pax_simple_rect(fb, hi ? la_channel_colors[ch] : 0xFF303840, LABEL_W - 16, y - 5, 10, 10);
    }

    // Ruler: newest data at the right edge
    pax_simple_rect(fb, COL_BAR_DARK, 0, TOPBAR_H, SCREEN_W, RULER_H);
    if (window > total) window = total;
    if (!ring || window < PLOT_W || !lv.rate) {
        draw_text(fb, COL_TEXT_DIM, PLOT_X + 4, TOPBAR_H + 1, "waiting for data...");
        return;
    }
    double tw = (double)window / lv.rate;
    char   label[32], t[24];
    la_format_time(t, sizeof(t), -tw);
    snprintf(label, sizeof(label), "%s", t);
    draw_text(fb, COL_TEXT_DIM, PLOT_X + 3, TOPBAR_H + 1, label);
    draw_text(fb, COL_TEXT_DIM, SCREEN_W - text_width("now") - 4, TOPBAR_H + 1, "now");

    // Columns: OR/AND over at most 128 evenly spaced samples per column
    uint64_t first = total - window;
    double   per   = (double)window / PLOT_W;
    int      step  = per > 128 ? (int)(per / 128) : 1;
    for (int x = 0; x < PLOT_W; x++) {
        uint64_t a = first + (uint64_t)(x * per);
        uint64_t b = first + (uint64_t)((x + 1) * per);
        if (b <= a) b = a + 1;
        uint8_t  o = 0, n = 0xFF;
        uint32_t pos = (uint32_t)(a % ring_size);
        for (uint64_t i = a; i < b; i += step) {
            uint8_t s  = ring[pos];
            o         |= s;
            n         &= s;
            pos       += step;
            if (pos >= ring_size) pos -= ring_size;
        }
        s_col_or[x]    = o;
        s_col_and[x]   = n;
        s_col_valid[x] = true;
    }
    draw_columns(fb, rows, s_col_or, s_col_and, PLOT_W, PLOT_X, s_col_valid);
}
