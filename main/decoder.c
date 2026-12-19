// Protocol decoder framework: configuration helpers, annotation storage and sample search helpers
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "decoder.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define DEC_REALLOC(p, s) heap_caps_realloc((p), (s), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define DEC_FREE(p)       heap_caps_free(p)
#else
#define DEC_REALLOC(p, s) realloc((p), (s))
#define DEC_FREE(p)       free(p)
#endif

const char* const dec_type_names[DEC_TYPE_COUNT] = {"None", "UART", "I2C", "SPI"};
const char* const dec_fmt_names[DEC_FMT_COUNT]   = {"Hex", "ASCII", "Decimal", "Binary"};

void dec_config_defaults(dec_config_t* cfg, dec_type_t type) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->type = type;
    switch (type) {
        case DEC_UART:
            cfg->uart.rx        = 1;
            cfg->uart.data_bits = 8;
            cfg->uart.parity    = DEC_PARITY_NONE;
            cfg->uart.stop_bits = DEC_STOP_1;
            cfg->uart.msb_first = 0;
            cfg->uart.invert    = 0;
            cfg->uart.fmt       = DEC_FMT_ASCII;
            cfg->uart.baud      = 115200;
            break;
        case DEC_I2C:
            cfg->i2c.scl = 0;
            cfg->i2c.sda = 4;
            cfg->i2c.fmt = DEC_FMT_HEX;
            break;
        case DEC_SPI:
            cfg->spi.clk            = 2;
            cfg->spi.mosi           = 3;
            cfg->spi.miso           = DEC_PIN_NONE;
            cfg->spi.cs             = 6;
            cfg->spi.cpol           = 0;
            cfg->spi.cpha           = 0;
            cfg->spi.cs_active_high = 0;
            cfg->spi.word_bits      = 8;
            cfg->spi.msb_first      = 1;
            cfg->spi.fmt            = DEC_FMT_HEX;
            break;
        default:
            break;
    }
}

static bool pin_ok(uint8_t p, bool optional) {
    return p < 8 || (optional && p == DEC_PIN_NONE);
}

bool dec_config_valid(const dec_config_t* cfg, const char** reason) {
    const char* r = NULL;
    switch (cfg->type) {
        case DEC_NONE:
            break;
        case DEC_UART:
            if (!pin_ok(cfg->uart.rx, false))
                r = "RX pin not set";
            else if (cfg->uart.baud < 50 || cfg->uart.baud > 20000000)
                r = "Invalid baud rate";
            else if (cfg->uart.data_bits < 5 || cfg->uart.data_bits > 9)
                r = "Invalid data bits";
            else if (cfg->uart.parity > DEC_PARITY_ODD || cfg->uart.stop_bits > DEC_STOP_2)
                r = "Invalid framing";
            else if (cfg->uart.fmt >= DEC_FMT_COUNT)
                r = "Invalid format";
            break;
        case DEC_I2C:
            if (!pin_ok(cfg->i2c.scl, false) || !pin_ok(cfg->i2c.sda, false))
                r = "SCL/SDA pin not set";
            else if (cfg->i2c.scl == cfg->i2c.sda)
                r = "SCL and SDA on the same pin";
            else if (cfg->i2c.fmt >= DEC_FMT_COUNT)
                r = "Invalid format";
            break;
        case DEC_SPI:
            if (!pin_ok(cfg->spi.clk, false))
                r = "CLK pin not set";
            else if (!pin_ok(cfg->spi.mosi, true) || !pin_ok(cfg->spi.miso, true) || !pin_ok(cfg->spi.cs, true))
                r = "Invalid pin";
            else if (cfg->spi.mosi == DEC_PIN_NONE && cfg->spi.miso == DEC_PIN_NONE)
                r = "No MOSI or MISO pin";
            else if (cfg->spi.clk == cfg->spi.mosi || cfg->spi.clk == cfg->spi.miso || cfg->spi.clk == cfg->spi.cs)
                r = "CLK shares a pin";
            else if (cfg->spi.cs != DEC_PIN_NONE && (cfg->spi.cs == cfg->spi.mosi || cfg->spi.cs == cfg->spi.miso))
                r = "CS shares a pin";
            else if (cfg->spi.word_bits < 4 || cfg->spi.word_bits > 16)
                r = "Invalid word size";
            else if (cfg->spi.fmt >= DEC_FMT_COUNT)
                r = "Invalid format";
            break;
        default:
            r = "Unknown decoder";
            break;
    }
    if (reason) *reason = r;
    return r == NULL;
}

static void pin_name(char* out, size_t len, uint8_t p) {
    if (p == DEC_PIN_NONE)
        snprintf(out, len, "-");
    else
        snprintf(out, len, "D%u", p);
}

void dec_describe(const dec_config_t* cfg, char* out, size_t len) {
    static const char  parity_ch[] = {'N', 'E', 'O'};
    static const char* stop_str[]  = {"1", "1.5", "2"};
    char               a[8], b[8], c[8], d[8];
    switch (cfg->type) {
        case DEC_UART:
            pin_name(a, sizeof(a), cfg->uart.rx);
            snprintf(out, len, "UART RX=%s %lu %u%c%s%s", a, (unsigned long)cfg->uart.baud, cfg->uart.data_bits,
                     parity_ch[cfg->uart.parity % 3], stop_str[cfg->uart.stop_bits % 3],
                     cfg->uart.invert ? " inv" : "");
            break;
        case DEC_I2C:
            pin_name(a, sizeof(a), cfg->i2c.scl);
            pin_name(b, sizeof(b), cfg->i2c.sda);
            snprintf(out, len, "I2C SCL=%s SDA=%s", a, b);
            break;
        case DEC_SPI:
            pin_name(a, sizeof(a), cfg->spi.clk);
            pin_name(b, sizeof(b), cfg->spi.mosi);
            pin_name(c, sizeof(c), cfg->spi.miso);
            pin_name(d, sizeof(d), cfg->spi.cs);
            snprintf(out, len, "SPI CLK=%s MOSI=%s MISO=%s CS=%s mode %u", a, b, c, d,
                     (cfg->spi.cpol << 1) | cfg->spi.cpha);
            break;
        default:
            snprintf(out, len, "(none)");
            break;
    }
}

const char* dec_channel_role(const dec_config_t* cfg, int ch) {
    switch (cfg->type) {
        case DEC_UART:
            return (cfg->uart.rx == ch) ? "RX" : NULL;
        case DEC_I2C:
            if (cfg->i2c.scl == ch) return "SCL";
            if (cfg->i2c.sda == ch) return "SDA";
            return NULL;
        case DEC_SPI:
            if (cfg->spi.clk == ch) return "CLK";
            if (cfg->spi.mosi == ch) return "MOSI";
            if (cfg->spi.miso == ch) return "MISO";
            if (cfg->spi.cs == ch) return "CS";
            return NULL;
        default:
            return NULL;
    }
}

void dec_result_free(dec_result_t* res) {
    for (int r = 0; r < DEC_MAX_ROWS; r++) {
        if (res->rows[r].items) {
            DEC_FREE(res->rows[r].items);
        }
    }
    memset(res, 0, sizeof(*res));
}

void dec_row_init(dec_result_t* res, int row, const char* name) {
    if (row < 0 || row >= DEC_MAX_ROWS) return;
    snprintf(res->rows[row].name, sizeof(res->rows[row].name), "%s", name);
    if (res->nrows < row + 1) res->nrows = row + 1;
}

bool dec_add(dec_result_t* res, int row, uint32_t start, uint32_t end, dec_ann_kind_t kind, const char* text) {
    if (row < 0 || row >= DEC_MAX_ROWS) return false;
    dec_row_t* r = &res->rows[row];
    if (r->count >= r->capacity) {
        if (r->capacity >= DEC_MAX_ANNOTATIONS) {
            r->overflow = true;
            return false;
        }
        size_t cap = r->capacity ? r->capacity * 2 : 1024;
        if (cap > DEC_MAX_ANNOTATIONS) cap = DEC_MAX_ANNOTATIONS;
        dec_ann_t* items = DEC_REALLOC(r->items, cap * sizeof(dec_ann_t));
        if (!items) {
            r->overflow = true;
            return false;
        }
        r->items    = items;
        r->capacity = cap;
    }
    if (end <= start) end = start + 1;
    dec_ann_t* a = &r->items[r->count++];
    a->start     = start;
    a->end       = end;
    a->kind      = kind;
    snprintf(a->text, sizeof(a->text), "%s", text ? text : "");
    if (kind == ANN_ERROR) res->errors++;
    return true;
}

size_t dec_row_find(const dec_row_t* row, uint32_t sample) {
    size_t lo = 0, hi = row->count;
    while (lo < hi) {
        size_t mid = (lo + hi) / 2;
        if (row->items[mid].end <= sample)
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo;
}

size_t dec_find_change(const uint8_t* s, size_t from, size_t to, uint8_t mask, uint8_t ref) {
    ref      &= mask;
    size_t i  = from;
    while (i < to && (((uintptr_t)(s + i)) & 7)) {
        if ((s[i] & mask) != ref) return i;
        i++;
    }
    const uint64_t m64 = (uint64_t)mask * 0x0101010101010101ULL;
    const uint64_t r64 = (uint64_t)ref * 0x0101010101010101ULL;
    while (i + 8 <= to) {
        uint64_t w;
        memcpy(&w, s + i, 8);
        if ((w & m64) != r64) break;
        i += 8;
    }
    while (i < to) {
        if ((s[i] & mask) != ref) return i;
        i++;
    }
    return to;
}

void dec_format_value(char* out, size_t len, uint32_t v, int bits, dec_fmt_t fmt) {
    switch (fmt) {
        case DEC_FMT_ASCII:
            if (bits <= 8) {
                if (v >= 0x21 && v <= 0x7E) {
                    snprintf(out, len, "%c", (char)v);
                    return;
                }
                const char* esc = NULL;
                switch (v) {
                    case ' ':
                        esc = "SP";
                        break;
                    case '\r':
                        esc = "\\r";
                        break;
                    case '\n':
                        esc = "\\n";
                        break;
                    case '\t':
                        esc = "\\t";
                        break;
                    case 0:
                        esc = "\\0";
                        break;
                    default:
                        break;
                }
                if (esc) {
                    snprintf(out, len, "%s", esc);
                    return;
                }
            }
            snprintf(out, len, "[%0*lX]", (bits + 3) / 4, (unsigned long)v);
            return;
        case DEC_FMT_DEC:
            snprintf(out, len, "%lu", (unsigned long)v);
            return;
        case DEC_FMT_BIN: {
            size_t k = 0;
            for (int i = bits - 1; i >= 0 && k + 1 < len; i--) out[k++] = ((v >> i) & 1) ? '1' : '0';
            out[k] = '\0';
            return;
        }
        case DEC_FMT_HEX:
        default:
            snprintf(out, len, "%0*lX", (bits + 3) / 4, (unsigned long)v);
            return;
    }
}

int dec_run(const dec_config_t* cfg, const uint8_t* samples, size_t n, uint32_t rate, dec_result_t* out) {
    dec_result_free(out);
    if (!dec_config_valid(cfg, NULL) || !samples || n < 2 || rate == 0) return -1;
    switch (cfg->type) {
        case DEC_UART:
            return dec_uart_run(&cfg->uart, samples, n, rate, out);
        case DEC_I2C:
            return dec_i2c_run(&cfg->i2c, samples, n, rate, out);
        case DEC_SPI:
            return dec_spi_run(&cfg->spi, samples, n, rate, out);
        default:
            return 0;
    }
}
