// Waveform + annotation renderer and zoom/pan model
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "decoder.h"
#include "la_config.h"
#include "pax_gfx.h"
#include "summary.h"

// Screen layout
#define SCREEN_W      800
#define SCREEN_H      480
#define TOPBAR_H      24
#define RULER_H       20
#define INFOBAR_H     22
#define HINTBAR_H     22
#define LABEL_W       112
#define PLOT_X        LABEL_W
#define PLOT_W        (SCREEN_W - LABEL_W)
#define ROWS_Y        (TOPBAR_H + RULER_H)
#define ROWS_H        (SCREEN_H - TOPBAR_H - RULER_H - INFOBAR_H - HINTBAR_H)
#define DEC_ROW_H     24
#define MAX_VIEW_ROWS (LA_NUM_CHANNELS + LA_MAX_DECODERS * DEC_MAX_ROWS)

// Theme
#define COL_BG         0xFF0E1216
#define COL_BG_ALT     0xFF12181E
#define COL_BG_SEL     0xFF1C2A38
#define COL_BAR        0xFF1A2129
#define COL_BAR_DARK   0xFF151B22
#define COL_TEXT       0xFFE6EAF0
#define COL_TEXT_DIM   0xFF8A96A3
#define COL_GRID       0xFF222B34
#define COL_BORDER_DIM 0xFF3A4654
#define COL_ACCENT     0xFF3DA5FF
#define COL_TRIGGER    0xFFFF8C1A
#define COL_CURSOR_A   0xFF33E0E0
#define COL_CURSOR_B   0xFFFF5CE0
#define COL_CENTER     0xFF5A6673
#define COL_OK         0xFF3BC46A
#define COL_WARN       0xFFFFB020
#define COL_ERR        0xFFFF4A4A

#define FONT       pax_font_sky_mono
#define FONT_SIZE  18
#define FONT_SMALL 9

typedef struct {
    const dec_row_t* row;
    int              dec_idx;  // decoder slot
} view_dec_row_t;

typedef struct {
    // Data
    const uint8_t*   data;
    size_t           n;
    uint32_t         rate;
    int64_t          trigger;  // -1 if none
    const summary_t* sum;
    // Decoder rows and channel role labels
    int              ndec_rows;
    view_dec_row_t   dec_rows[LA_MAX_DECODERS * DEC_MAX_ROWS];
    char             ch_label[LA_NUM_CHANNELS][12];
    // View state
    double           start;  // sample at the left edge of the plot
    double           spp;    // samples per pixel
    int              sel;    // selected row (0..7 channels, then decoder rows)
    int64_t          cur_a, cur_b;
} view_t;

typedef struct {
    int  y, h;
    bool is_channel;
    int  index;  // channel number or decoder row index
} view_row_t;

int    view_layout(const view_t* v, view_row_t* rows);  // returns number of rows
int    view_num_rows(const view_t* v);
void   view_fit(view_t* v);
void   view_clamp(view_t* v);
void   view_zoom(view_t* v, double factor);
void   view_pan(view_t* v, double pixels);
void   view_center_on(view_t* v, double sample);
double view_center_sample(const view_t* v);
double view_sample_time(const view_t* v, double sample);  // seconds relative to the trigger (or start)

void view_draw(pax_buf_t* fb, const view_t* v);
// Live view during a capture: the newest `window` samples of the ring
void view_draw_live(pax_buf_t* fb, const view_t* v, const uint8_t* ring, uint32_t ring_size, uint64_t total,
                    uint64_t window, uint8_t levels);

// Shared drawing helpers
void draw_text(pax_buf_t* fb, uint32_t col, int x, int y, const char* text);
void draw_text_small(pax_buf_t* fb, uint32_t col, int x, int y, const char* text);
int  text_width(const char* text);
int  char_width(void);
void draw_hline(pax_buf_t* fb, uint32_t col, int x0, int x1, int y, int thick);
void draw_vline(pax_buf_t* fb, uint32_t col, int x, int y0, int y1);
