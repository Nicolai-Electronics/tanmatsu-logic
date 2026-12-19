// Simple modal widgets on top of pax: forms, message boxes, confirmation, progress
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "widgets.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include "bsp/device.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "gfx.h"
#include "storage.h"
#include "view.h"

#define PANEL_X  40
#define PANEL_Y  28
#define PANEL_W  720
#define PANEL_H  424
#define TITLE_H  30
#define ITEM_H   26
#define ITEMS_Y  (PANEL_Y + TITLE_H + 6)
#define FOOTER_Y (PANEL_Y + PANEL_H - 54)
#define HINT_Y   (PANEL_Y + PANEL_H - 27)
#define VISIBLE  ((FOOTER_Y - ITEMS_Y - 4) / ITEM_H)

#define COL_PANEL  0xFF1A2027
#define COL_BORDER 0xFF3A4654
#define COL_TITLE  0xFF243140

// ---------------------------------------------------------------------------------------------------------------
// Events

static QueueHandle_t s_queue = NULL;

bool widget_get_event(bsp_input_event_t* ev, uint32_t timeout_ms) {
    if (!s_queue) bsp_input_get_queue(&s_queue);
    if (xQueueReceive(s_queue, ev, timeout_ms == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return false;
    }
    if (ev->type == INPUT_EVENT_TYPE_ACTION && ev->args_action.type == BSP_INPUT_ACTION_TYPE_SD_CARD) {
        storage_sd_event(ev->args_action.state);
    }
    if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_F1)) {
        bsp_device_restart_to_launcher();
    }
    return true;
}

bool ev_nav(const bsp_input_event_t* ev, bsp_input_navigation_key_t key) {
    return ev->type == INPUT_EVENT_TYPE_NAVIGATION && ev->args_navigation.state && ev->args_navigation.key == key;
}

char ev_char(const bsp_input_event_t* ev) {
    if (ev->type != INPUT_EVENT_TYPE_KEYBOARD) return 0;
    char c = ev->args_keyboard.ascii;
    return (c >= 0x20 && c < 0x7F) ? c : 0;
}

static uint32_t ev_mods(const bsp_input_event_t* ev) {
    if (ev->type == INPUT_EVENT_TYPE_NAVIGATION) return ev->args_navigation.modifiers;
    if (ev->type == INPUT_EVENT_TYPE_KEYBOARD) return ev->args_keyboard.modifiers;
    return 0;
}

bool ev_shift(const bsp_input_event_t* ev) {
    return (ev_mods(ev) & BSP_INPUT_MODIFIER_SHIFT) != 0;
}

bool ev_fn(const bsp_input_event_t* ev) {
    return (ev_mods(ev) & BSP_INPUT_MODIFIER_FUNCTION) != 0;
}

// ---------------------------------------------------------------------------------------------------------------
// Panels

void widget_dim(void) {
    gfx_lock();
    pax_simple_rect(gfx_fb(), 0xB0000000, 0, 0, SCREEN_W, SCREEN_H);
    gfx_unlock();
}

void widget_panel(pax_buf_t* fb, int x, int y, int w, int h, const char* title) {
    pax_simple_rect(fb, COL_BORDER, x - 1, y - 1, w + 2, h + 2);
    pax_simple_rect(fb, COL_PANEL, x, y, w, h);
    pax_simple_rect(fb, COL_TITLE, x, y, w, TITLE_H);
    pax_simple_rect(fb, COL_ACCENT, x, y + TITLE_H - 2, w, 2);
    if (title) draw_text(fb, COL_TEXT, x + 10, y + (TITLE_H - FONT_SIZE) / 2, title);
}

// Word-wrapping text drawing, returns the y below the text
static int draw_wrapped(pax_buf_t* fb, uint32_t col, int x, int y, int w, const char* text) {
    int  cw    = char_width();
    int  max_c = w / cw;
    char line[80];
    while (*text) {
        const char* nl  = strchr(text, '\n');
        int         len = nl ? (int)(nl - text) : (int)strlen(text);
        if (len > max_c) {
            int cut = max_c;
            while (cut > 0 && text[cut] != ' ') cut--;
            if (cut == 0) cut = max_c;
            len = cut;
        }
        if (len > (int)sizeof(line) - 1) len = sizeof(line) - 1;
        memcpy(line, text, len);
        line[len] = 0;
        draw_text(fb, col, x, y, line);
        y    += FONT_SIZE + 4;
        text += len;
        while (*text == ' ') text++;
        if (*text == '\n') text++;
    }
    return y;
}

void widget_message(const char* title, const char* text, uint32_t col) {
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    int        w = 600, h = 220;
    int        x = (SCREEN_W - w) / 2, y = (SCREEN_H - h) / 2;
    widget_panel(fb, x, y, w, h, title);
    draw_wrapped(fb, col ? col : COL_TEXT, x + 14, y + TITLE_H + 14, w - 28, text);
    draw_text(fb, COL_TEXT_DIM, x + 14, y + h - FONT_SIZE - 8, "Press Enter or Esc");
    gfx_blit();
    gfx_unlock();
    bsp_input_event_t ev;
    for (;;) {
        if (!widget_get_event(&ev, UINT32_MAX)) continue;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_RETURN) || ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_ESC) ||
            ev_char(&ev) == ' ') {
            break;
        }
    }
}

bool widget_confirm(const char* title, const char* text) {
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    int        w = 600, h = 220;
    int        x = (SCREEN_W - w) / 2, y = (SCREEN_H - h) / 2;
    widget_panel(fb, x, y, w, h, title);
    draw_wrapped(fb, COL_TEXT, x + 14, y + TITLE_H + 14, w - 28, text);
    draw_text(fb, COL_WARN, x + 14, y + h - FONT_SIZE - 8, "Enter/Y = yes    Esc/N = no");
    gfx_blit();
    gfx_unlock();
    bsp_input_event_t ev;
    for (;;) {
        if (!widget_get_event(&ev, UINT32_MAX)) continue;
        char c = tolower((unsigned char)ev_char(&ev));
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_RETURN) || c == 'y') return true;
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_ESC) || c == 'n') return false;
    }
}

void widget_progress(const char* title, const char* text, float fraction) {
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    int        w = 560, h = 130;
    int        x = (SCREEN_W - w) / 2, y = (SCREEN_H - h) / 2;
    widget_panel(fb, x, y, w, h, title);
    draw_text(fb, COL_TEXT, x + 14, y + TITLE_H + 12, text);
    int bx = x + 14, by = y + TITLE_H + 46, bw = w - 28, bh = 22;
    pax_simple_rect(fb, COL_BORDER, bx, by, bw, bh);
    if (fraction < 0) fraction = 0;
    if (fraction > 1) fraction = 1;
    pax_simple_rect(fb, COL_ACCENT, bx + 2, by + 2, (bw - 4) * fraction, bh - 4);
    char pct[8];
    snprintf(pct, sizeof(pct), "%d%%", (int)(fraction * 100 + 0.5f));
    draw_text(fb, COL_TEXT, bx + bw / 2 - text_width(pct) / 2, by + 2, pct);
    gfx_blit();
    gfx_unlock();
}

// ---------------------------------------------------------------------------------------------------------------
// Form

void form_clear(form_t* f) {
    f->nitems = 0;
}

form_item_t* form_add(form_t* f, form_kind_t kind, int id, const char* label) {
    if (f->nitems >= FORM_MAX_ITEMS) return NULL;
    form_item_t* it = &f->items[f->nitems++];
    memset(it, 0, sizeof(*it));
    it->kind = kind;
    it->id   = id;
    snprintf(it->label, sizeof(it->label), "%s", label);
    return it;
}

static bool selectable(const form_item_t* it) {
    return it->kind != FORM_INFO && it->kind != FORM_HEADER;
}

static void fix_selection(form_t* f, int dir) {
    if (f->nitems == 0) {
        f->sel = 0;
        return;
    }
    if (f->sel < 0) f->sel = 0;
    if (f->sel >= f->nitems) f->sel = f->nitems - 1;
    int start = f->sel;
    while (!selectable(&f->items[f->sel])) {
        f->sel += dir;
        if (f->sel < 0 || f->sel >= f->nitems) {
            // try the other direction
            dir       = -dir;
            f->sel    = start;
            int guard = f->nitems;
            while (!selectable(&f->items[f->sel]) && guard--) {
                f->sel += dir;
                if (f->sel < 0 || f->sel >= f->nitems) {
                    f->sel = start;
                    return;
                }
            }
            break;
        }
    }
    // keep visible
    if (f->sel < f->scroll) f->scroll = f->sel;
    if (f->sel >= f->scroll + VISIBLE) f->scroll = f->sel - VISIBLE + 1;
    // show the header above the first item when scrolled to the top
    if (f->scroll == 1 && !selectable(&f->items[0])) f->scroll = 0;
    if (f->scroll > f->nitems - VISIBLE) f->scroll = f->nitems - VISIBLE;
    if (f->scroll < 0) f->scroll = 0;
}

void form_select(form_t* f, int id) {
    for (int i = 0; i < f->nitems; i++) {
        if (f->items[i].id == id && selectable(&f->items[i])) {
            f->sel = i;
            fix_selection(f, 1);
            return;
        }
    }
}

void form_draw(form_t* f) {
    gfx_lock();
    pax_buf_t* fb = gfx_fb();
    widget_panel(fb, PANEL_X, PANEL_Y, PANEL_W, PANEL_H, f->title);
    int label_w = f->label_w ? f->label_w : 250;
    int cw      = char_width();
    // right edge of right-aligned values: keep a column free for the scroll indicators when the list scrolls
    int ind_x   = PANEL_X + PANEL_W - 10 - cw;
    int right   = f->nitems > VISIBLE ? ind_x - 8 : PANEL_X + PANEL_W - 14;
    for (int r = 0; r < VISIBLE; r++) {
        int idx = f->scroll + r;
        if (idx >= f->nitems) break;
        form_item_t* it  = &f->items[idx];
        int          y   = ITEMS_Y + r * ITEM_H;
        bool         sel = (idx == f->sel);
        int          ty  = y + (ITEM_H - FONT_SIZE) / 2;
        if (sel) pax_simple_rect(fb, COL_BG_SEL, PANEL_X + 4, y, PANEL_W - 8, ITEM_H);
        if (sel) pax_simple_rect(fb, COL_ACCENT, PANEL_X + 4, y, 3, ITEM_H);
        char value[96] = "";
        if (f->value && it->kind != FORM_HEADER) f->value(f, it, value, sizeof(value));
        switch (it->kind) {
            case FORM_HEADER:
                draw_text(fb, COL_ACCENT, PANEL_X + 14, ty, it->label);
                pax_simple_rect(fb, COL_BORDER, PANEL_X + 14 + text_width(it->label) + 8, y + ITEM_H / 2,
                                PANEL_W - 36 - text_width(it->label), 1);
                break;
            case FORM_INFO:
                draw_text(fb, COL_TEXT_DIM, PANEL_X + 14, ty, it->label);
                if (value[0]) draw_text(fb, COL_TEXT_DIM, PANEL_X + 14 + label_w, ty, value);
                break;
            case FORM_ACTION:
                draw_text(fb, sel ? COL_TEXT : COL_ACCENT, PANEL_X + 14, ty, it->label);
                if (value[0]) {
                    draw_text(fb, COL_TEXT_DIM, right - text_width(value), ty, value);
                }
                break;
            case FORM_VALUE:
            case FORM_TEXT: {
                draw_text(fb, sel ? COL_TEXT : COL_TEXT_DIM, PANEL_X + 14, ty, it->label);
                int vx = PANEL_X + 14 + label_w;
                if (sel && f->editing) {
                    char buf[80];
                    snprintf(buf, sizeof(buf), "%s_", f->edit);
                    pax_simple_rect(fb, 0xFF0B0F13, vx - 4, y + 2, PANEL_W - label_w - 28, ITEM_H - 4);
                    draw_text(fb, COL_WARN, vx, ty, buf);
                } else if (sel && it->kind == FORM_VALUE && f->change) {
                    char buf[110];
                    snprintf(buf, sizeof(buf), "< %s >", value);
                    draw_text(fb, COL_TEXT, vx - 2 * cw, ty, buf);
                } else {
                    draw_text(fb, sel ? COL_TEXT : 0xFFB8C4D0, vx, ty, value);
                }
                break;
            }
        }
    }
    // scroll indicators
    if (f->scroll > 0) draw_text(fb, COL_TEXT_DIM, ind_x, ITEMS_Y - 4, "^");
    if (f->scroll + VISIBLE < f->nitems) {
        draw_text(fb, COL_TEXT_DIM, ind_x, ITEMS_Y + VISIBLE * ITEM_H - FONT_SIZE, "v");
    }
    pax_simple_rect(fb, COL_BORDER, PANEL_X, FOOTER_Y - 2, PANEL_W, 1);
    if (f->footer[0]) draw_text(fb, f->footer_col ? f->footer_col : COL_TEXT, PANEL_X + 14, FOOTER_Y + 2, f->footer);
    const char* hint = f->editing ? "Type text  Enter = OK  Esc = cancel"
                                  : (f->hint ? f->hint : "Up/Down select  Left/Right change  Enter edit  Esc close");
    draw_text(fb, COL_TEXT_DIM, PANEL_X + 14, HINT_Y + 2, hint);
    gfx_blit();
    gfx_unlock();
}

static void move_sel(form_t* f, int delta) {
    if (f->nitems == 0) return;
    int dir = delta > 0 ? 1 : -1;
    int n   = delta > 0 ? delta : -delta;
    int s   = f->sel;
    while (n--) {
        int t = s + dir;
        while (t >= 0 && t < f->nitems && !selectable(&f->items[t])) t += dir;
        if (t < 0 || t >= f->nitems) break;
        s = t;
    }
    f->sel = s;
    fix_selection(f, dir);
}

static void handle_edit(form_t* f, const bsp_input_event_t* ev) {
    form_item_t* it  = &f->items[f->sel];
    size_t       max = f->edit_max ? f->edit_max : sizeof(f->edit) - 1;
    if (max > sizeof(f->edit) - 1) max = sizeof(f->edit) - 1;
    if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_ESC)) {
        f->editing = false;
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_RETURN)) {
        f->editing = false;
        if (f->commit) f->commit(f, it, f->edit);
    } else if (ev_nav(ev, BSP_INPUT_NAVIGATION_KEY_BACKSPACE)) {
        size_t l = strlen(f->edit);
        if (l) f->edit[l - 1] = 0;
    } else {
        char c = ev_char(ev);
        if (!c) return;
        if (f->edit_numeric && !isdigit((unsigned char)c)) return;
        size_t l = strlen(f->edit);
        if (l < max) {
            f->edit[l]     = c;
            f->edit[l + 1] = 0;
        }
    }
}

static void start_edit(form_t* f, form_item_t* it) {
    char value[96] = "";
    if (f->value) f->value(f, it, value, sizeof(value));
    snprintf(f->edit, sizeof(f->edit), "%s", value);
    f->editing = true;
}

void form_run(form_t* f) {
    f->closed  = false;
    f->editing = false;
    fix_selection(f, 1);
    form_draw(f);
    bsp_input_event_t ev;
    while (!f->closed) {
        if (!widget_get_event(&ev, 1000)) {
            form_draw(f);  // periodic refresh (status values)
            continue;
        }
        if (f->editing) {
            handle_edit(f, &ev);
            form_draw(f);
            continue;
        }
        form_item_t* it = f->nitems ? &f->items[f->sel] : NULL;
        if (f->key && f->key(f, it, &ev)) {
            if (!f->closed) {
                fix_selection(f, 1);
                form_draw(f);
            }
            continue;
        }
        if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_ESC)) {
            if (f->close) f->close(f);
            f->closed = true;
            break;
        } else if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_UP)) {
            move_sel(f, -1);
        } else if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_DOWN)) {
            move_sel(f, 1);
        } else if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_PGUP)) {
            move_sel(f, -VISIBLE);
        } else if (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_PGDN)) {
            move_sel(f, VISIBLE);
        } else if (it && (ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_LEFT) || ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_RIGHT))) {
            int delta = ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_LEFT) ? -1 : 1;
            if (ev_shift(&ev)) delta *= 10;
            if (it->kind == FORM_VALUE && f->change) f->change(f, it, delta);
        } else if (it && ev_nav(&ev, BSP_INPUT_NAVIGATION_KEY_RETURN)) {
            form_result_t res = FORM_STAY;
            if (it->kind == FORM_TEXT) {
                res = FORM_EDIT;
            } else if (f->enter) {
                res = f->enter(f, it);
            }
            if (res == FORM_EDIT) {
                start_edit(f, &f->items[f->sel]);
            } else if (res == FORM_CLOSE) {
                f->closed = true;
                break;
            }
        } else {
            continue;  // nothing changed
        }
        if (!f->closed) {
            fix_selection(f, 1);
            form_draw(f);
        }
    }
}
