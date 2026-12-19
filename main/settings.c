// Settings tables, defaults, NVS persistence and formatting helpers
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "la_config.h"
#include "nvs.h"

static const char TAG[] = "settings";

// clang-format off
const la_rate_t la_rates[] = {
    {160000000, LA_CLK_PLL160, "160 MHz"},
    { 80000000, LA_CLK_PLL160, "80 MHz"},
    { 40000000, LA_CLK_PLL160, "40 MHz"},
    { 32000000, LA_CLK_PLL160, "32 MHz"},
    { 20000000, LA_CLK_PLL160, "20 MHz"},
    { 16000000, LA_CLK_PLL160, "16 MHz"},
    { 10000000, LA_CLK_PLL160, "10 MHz"},
    {  8000000, LA_CLK_PLL160, "8 MHz"},
    {  5000000, LA_CLK_PLL160, "5 MHz"},
    {  4000000, LA_CLK_PLL160, "4 MHz"},
    {  2000000, LA_CLK_PLL160, "2 MHz"},
    {  1000000, LA_CLK_PLL160, "1 MHz"},
    {   800000, LA_CLK_PLL160, "800 kHz"},
    {   500000, LA_CLK_XTAL,   "500 kHz"},
    {   400000, LA_CLK_XTAL,   "400 kHz"},
    {   250000, LA_CLK_XTAL,   "250 kHz"},
    {   200000, LA_CLK_XTAL,   "200 kHz"},
    {   160000, LA_CLK_XTAL,   "160 kHz"},
};
const size_t la_num_rates = sizeof(la_rates) / sizeof(la_rates[0]);

const la_depth_t la_depths[] = {
    {   64 * 1024, "64 k"},
    {  128 * 1024, "128 k"},
    {  256 * 1024, "256 k"},
    {  512 * 1024, "512 k"},
    { 1024 * 1024, "1 M"},
    { 2048 * 1024, "2 M"},
    { 4096 * 1024, "4 M"},
    { 8192 * 1024, "8 M"},
    {16384 * 1024, "16 M"},
    {24576 * 1024, "24 M"},
};
const size_t la_num_depths = sizeof(la_depths) / sizeof(la_depths[0]);
// clang-format on

const uint8_t la_pretrig_percent[] = {0, 5, 10, 25, 50, 75, 90};
const size_t  la_num_pretrig       = sizeof(la_pretrig_percent);

const char* la_trigger_names[LA_TRIG_COUNT] = {"None", "Rising", "Falling", "Any edge", "High", "Low"};
const char* la_bias_names[LA_BIAS_COUNT]    = {"None", "Pull-up", "Pull-down"};

// Resistor colour code, brightened for a dark background
const uint32_t la_channel_colors[LA_NUM_CHANNELS] = {
    0xFFC8C8C8,  // D0 black -> light grey
    0xFFC07840,  // D1 brown
    0xFFFF4040,  // D2 red
    0xFFFF9C20,  // D3 orange
    0xFFFFE030,  // D4 yellow
    0xFF40E040,  // D5 green
    0xFF50A0FF,  // D6 blue
    0xFFC070FF,  // D7 violet
};

la_settings_t g_settings;

void la_settings_defaults(la_settings_t* s) {
    memset(s, 0, sizeof(*s));
    s->version     = LA_SETTINGS_VERSION;
    s->rate_idx    = 6;  // 10 MHz
    s->depth_idx   = 4;  // 1 M
    s->trig_type   = LA_TRIG_NONE;
    s->trig_ch     = 0;
    s->pretrig_idx = 2;  // 10 %
    s->bias        = LA_BIAS_NONE;
    s->location    = LA_LOC_SD;
    s->gen_sq_idx  = 2;  // 100 kHz
    for (int i = 0; i < LA_MAX_DECODERS; i++) {
        dec_config_defaults(&s->dec[i], DEC_NONE);
    }
    // The CATT I2C pins are a natural default
    dec_config_defaults(&s->dec[0], DEC_I2C);
}

static bool settings_valid(const la_settings_t* s) {
    if (s->version != LA_SETTINGS_VERSION) return false;
    if (s->rate_idx >= la_num_rates || s->depth_idx >= la_num_depths) return false;
    if (s->trig_type >= LA_TRIG_COUNT || s->trig_ch >= LA_NUM_CHANNELS) return false;
    if (s->pretrig_idx >= la_num_pretrig || s->bias >= LA_BIAS_COUNT || s->location >= LA_LOC_COUNT) return false;
    for (int i = 0; i < LA_MAX_DECODERS; i++) {
        if (s->dec[i].type >= DEC_TYPE_COUNT) return false;
        if (s->dec[i].type != DEC_NONE && !dec_config_valid(&s->dec[i], NULL)) return false;
    }
    return true;
}

void la_settings_load(void) {
    la_settings_defaults(&g_settings);
    nvs_handle_t h;
    if (nvs_open("logic", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    la_settings_t tmp;
    size_t        len = sizeof(tmp);
    if (nvs_get_blob(h, "settings", &tmp, &len) == ESP_OK && len == sizeof(tmp) && settings_valid(&tmp)) {
        g_settings = tmp;
        ESP_LOGI(TAG, "Settings loaded");
    } else {
        ESP_LOGI(TAG, "Using default settings");
    }
    nvs_close(h);
}

void la_settings_save(void) {
    nvs_handle_t h;
    if (nvs_open("logic", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "Failed to open NVS");
        return;
    }
    if (nvs_set_blob(h, "settings", &g_settings, sizeof(g_settings)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

// ---------------------------------------------------------------------------------------------------------------

static void trim_zeros(char* s) {
    char* dot = strchr(s, '.');
    if (!dot) return;
    char* end = s + strlen(s) - 1;
    while (end > dot && *end == '0') *end-- = '\0';
    if (end == dot) *end = '\0';
}

void la_format_rate(char* out, size_t len, uint32_t rate_hz) {
    char num[16];
    if (rate_hz >= 1000000) {
        snprintf(num, sizeof(num), "%.3f", rate_hz / 1e6);
        trim_zeros(num);
        snprintf(out, len, "%s MHz", num);
    } else if (rate_hz >= 1000) {
        snprintf(num, sizeof(num), "%.3f", rate_hz / 1e3);
        trim_zeros(num);
        snprintf(out, len, "%s kHz", num);
    } else {
        snprintf(out, len, "%lu Hz", (unsigned long)rate_hz);
    }
}

void la_format_time(char* out, size_t len, double t) {
    const char* unit;
    double      v;
    double      a = fabs(t);
    if (a >= 1.0 || a == 0.0) {
        v    = t;
        unit = "s";
    } else if (a >= 1e-3) {
        v    = t * 1e3;
        unit = "ms";
    } else if (a >= 1e-6) {
        v    = t * 1e6;
        unit = "us";
    } else {
        v    = t * 1e9;
        unit = "ns";
    }
    char   num[24];
    double av = fabs(v);
    snprintf(num, sizeof(num), av >= 100 ? "%.1f" : (av >= 10 ? "%.2f" : "%.3f"), v);
    trim_zeros(num);
    snprintf(out, len, "%s %s", num, unit);
}

void la_format_count(char* out, size_t len, uint64_t n) {
    if (n >= 1024 * 1024 && (n % (1024 * 1024)) == 0) {
        snprintf(out, len, "%lluM", (unsigned long long)(n / (1024 * 1024)));
    } else if (n >= 1024 && (n % 1024) == 0) {
        snprintf(out, len, "%lluk", (unsigned long long)(n / 1024));
    } else if (n >= 1000000) {
        snprintf(out, len, "%.2fM", n / 1e6);
    } else if (n >= 10000) {
        snprintf(out, len, "%.1fk", n / 1e3);
    } else {
        snprintf(out, len, "%llu", (unsigned long long)n);
    }
}
