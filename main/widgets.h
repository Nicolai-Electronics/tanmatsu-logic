// Simple modal widgets on top of pax: forms, message boxes, confirmation, progress
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp/input.h"

#define FORM_MAX_ITEMS 72

typedef enum {
    FORM_VALUE = 0,  // value changed with left/right (Enter may start text editing, see form_t.enter)
    FORM_TEXT,       // Enter edits the text
    FORM_ACTION,     // Enter runs an action
    FORM_INFO,       // static text, not selectable
    FORM_HEADER,     // section header, not selectable
} form_kind_t;

typedef struct {
    form_kind_t kind;
    int         id;
    int         arg;
    char        label[48];
} form_item_t;

typedef enum {
    FORM_STAY = 0,
    FORM_CLOSE,
    FORM_EDIT,  // start editing the item's value as text
} form_result_t;

typedef struct form form_t;

struct form {
    const char* title;
    form_item_t items[FORM_MAX_ITEMS];
    int         nitems;
    int         sel;
    int         scroll;
    int         label_w;  // label column width in pixels (0 = default)
    void*       ctx;
    // Callbacks (all optional)
    void (*value)(form_t* f, const form_item_t* it, char* buf, size_t len);
    void (*change)(form_t* f, const form_item_t* it, int delta);
    form_result_t (*enter)(form_t* f, const form_item_t* it);
    void (*commit)(form_t* f, const form_item_t* it, const char* text);          // after text editing
    bool (*key)(form_t* f, const form_item_t* it, const bsp_input_event_t* ev);  // return true if consumed
    void (*close)(form_t* f);                                                    // Esc pressed (before closing)
    // Footer line (status / validation)
    char        footer[96];
    uint32_t    footer_col;
    const char* hint;
    // Text editing state
    bool        editing;
    char        edit[64];
    size_t      edit_max;  // max characters (0 = sizeof(edit)-1)
    bool        edit_numeric;
    bool        closed;
};

void         form_clear(form_t* f);
form_item_t* form_add(form_t* f, form_kind_t kind, int id, const char* label);
void         form_run(form_t* f);
// Select the first item with the given id
void         form_select(form_t* f, int id);
// Redraw the form (e.g. from a callback after changing items)
void         form_draw(form_t* f);

void widget_message(const char* title, const char* text, uint32_t col);
bool widget_confirm(const char* title, const char* text);
void widget_progress(const char* title, const char* text, float fraction);
// Draw a dialog panel with a title bar (call with the gfx lock held); content starts at y + WIDGET_TITLE_H
#define WIDGET_TITLE_H 30
#include "pax_gfx.h"
void widget_panel(pax_buf_t* fb, int x, int y, int w, int h, const char* title);
// Dim the current screen contents (call once before showing a dialog on top of the main view)
void widget_dim(void);

// Wait for the next input event (handles the SD card action events globally). Returns false on timeout.
bool widget_get_event(bsp_input_event_t* ev, uint32_t timeout_ms);
// Helpers for event classification
bool ev_nav(const bsp_input_event_t* ev, bsp_input_navigation_key_t key);  // navigation key pressed
char ev_char(const bsp_input_event_t* ev);                                 // printable char or 0
bool ev_shift(const bsp_input_event_t* ev);
bool ev_fn(const bsp_input_event_t* ev);  // FN held
