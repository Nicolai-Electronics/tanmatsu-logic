// Shared configuration, constants and settings for the Tanmatsu logic analyzer
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "decoder.h"

#define LA_NUM_CHANNELS 8
#define LA_PIN_NONE     0xFF
#define LA_MAX_DECODERS 4

#define LA_APP_VERSION "1.0.0"

typedef enum {
    LA_TRIG_NONE = 0,
    LA_TRIG_RISING,
    LA_TRIG_FALLING,
    LA_TRIG_ANY_EDGE,
    LA_TRIG_HIGH,
    LA_TRIG_LOW,
    LA_TRIG_COUNT,
} la_trigger_type_t;

typedef enum {
    LA_BIAS_NONE = 0,
    LA_BIAS_PULLUP,
    LA_BIAS_PULLDOWN,
    LA_BIAS_COUNT,
} la_bias_t;

typedef enum {
    LA_CLK_PLL160 = 0,  // PLL_F160M (160 MHz)
    LA_CLK_XTAL,        // XTAL (40 MHz)
} la_clk_t;

typedef struct {
    uint32_t    rate_hz;
    la_clk_t    clk;
    const char* label;
} la_rate_t;

typedef struct {
    uint32_t    samples;
    const char* label;
} la_depth_t;

typedef enum {
    LA_LOC_SD = 0,
    LA_LOC_INT,
    LA_LOC_COUNT,
} la_location_t;

#define LA_SETTINGS_VERSION 3

typedef struct {
    uint32_t     version;
    uint8_t      rate_idx;
    uint8_t      depth_idx;
    uint8_t      trig_type;    // la_trigger_type_t
    uint8_t      trig_ch;      // 0..7
    uint8_t      pretrig_idx;  // index into la_pretrig_percent
    uint8_t      bias;         // la_bias_t
    uint8_t      location;     // la_location_t
    uint8_t      gen_sq_idx;   // signal generator square wave frequency index
    dec_config_t dec[LA_MAX_DECODERS];
} la_settings_t;

extern const la_rate_t  la_rates[];
extern const size_t     la_num_rates;
extern const la_depth_t la_depths[];
extern const size_t     la_num_depths;
extern const uint8_t    la_pretrig_percent[];
extern const size_t     la_num_pretrig;
extern const char*      la_trigger_names[LA_TRIG_COUNT];
extern const char*      la_bias_names[LA_BIAS_COUNT];

// Channel colours (resistor colour code, brightened for a dark background)
extern const uint32_t la_channel_colors[LA_NUM_CHANNELS];

// Global settings instance (owned by settings.c)
extern la_settings_t g_settings;

void la_settings_defaults(la_settings_t* s);
void la_settings_load(void);
void la_settings_save(void);

// Formatting helpers
void la_format_rate(char* out, size_t len, uint32_t rate_hz);
void la_format_time(char* out, size_t len, double seconds);
void la_format_count(char* out, size_t len, uint64_t count);
