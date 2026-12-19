// Protocol decoders (UART, I2C, SPI) for 8-bit logic samples.
// Plain C, no ESP-IDF dependencies: also compiled for the host tests in tools/host_test.
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEC_PIN_NONE 0xFF
#define DEC_MAX_ROWS 2
#define DEC_TEXT_LEN 24

typedef enum {
    DEC_NONE = 0,
    DEC_UART,
    DEC_I2C,
    DEC_SPI,
    DEC_TYPE_COUNT,
} dec_type_t;

typedef enum {
    DEC_FMT_HEX = 0,
    DEC_FMT_ASCII,
    DEC_FMT_DEC,
    DEC_FMT_BIN,
    DEC_FMT_COUNT,
} dec_fmt_t;

typedef enum {
    DEC_PARITY_NONE = 0,
    DEC_PARITY_EVEN,
    DEC_PARITY_ODD,
} dec_parity_t;

typedef enum {
    DEC_STOP_1 = 0,
    DEC_STOP_1_5,
    DEC_STOP_2,
} dec_stop_t;

typedef struct {
    uint8_t  rx;         // channel 0..7
    uint8_t  data_bits;  // 5..9
    uint8_t  parity;     // dec_parity_t
    uint8_t  stop_bits;  // dec_stop_t
    uint8_t  msb_first;  // 0 = LSB first (standard)
    uint8_t  invert;     // 1 = idle low
    uint8_t  fmt;        // dec_fmt_t
    uint8_t  reserved;
    uint32_t baud;
} dec_uart_cfg_t;

typedef struct {
    uint8_t scl;
    uint8_t sda;
    uint8_t fmt;
    uint8_t reserved;
} dec_i2c_cfg_t;

typedef struct {
    uint8_t clk;
    uint8_t mosi;            // DEC_PIN_NONE if unused
    uint8_t miso;            // DEC_PIN_NONE if unused
    uint8_t cs;              // DEC_PIN_NONE if unused
    uint8_t cpol;            // clock polarity
    uint8_t cpha;            // clock phase
    uint8_t cs_active_high;  // 0 = CS active low (standard)
    uint8_t word_bits;       // 4..16
    uint8_t msb_first;       // 1 = MSB first (standard)
    uint8_t fmt;             // dec_fmt_t
    uint8_t reserved[2];
} dec_spi_cfg_t;

typedef struct {
    uint8_t type;  // dec_type_t
    uint8_t reserved[3];
    union {
        dec_uart_cfg_t uart;
        dec_i2c_cfg_t  i2c;
        dec_spi_cfg_t  spi;
    };
} dec_config_t;

typedef enum {
    ANN_DATA = 0,
    ANN_ADDR,
    ANN_START,
    ANN_STOP,
    ANN_ACK,
    ANN_NACK,
    ANN_ERROR,
    ANN_KIND_COUNT,
} dec_ann_kind_t;

typedef struct {
    uint32_t start;  // first sample (inclusive)
    uint32_t end;    // last sample (exclusive)
    uint8_t  kind;   // dec_ann_kind_t
    char     text[DEC_TEXT_LEN - 1];
} dec_ann_t;

typedef struct {
    char       name[16];  // row label, e.g. "UART RX", "MOSI"
    dec_ann_t* items;     // sorted by start sample
    size_t     count;
    size_t     capacity;
    bool       overflow;  // annotation limit reached
} dec_row_t;

typedef struct {
    dec_row_t rows[DEC_MAX_ROWS];
    int       nrows;
    uint32_t  errors;  // number of error annotations
} dec_result_t;

// Maximum number of annotations per row (memory limit)
#ifndef DEC_MAX_ANNOTATIONS
#define DEC_MAX_ANNOTATIONS (256 * 1024)
#endif

extern const char* const dec_type_names[DEC_TYPE_COUNT];
extern const char* const dec_fmt_names[DEC_FMT_COUNT];

// Fill a config with sensible defaults for the given decoder type
void dec_config_defaults(dec_config_t* cfg, dec_type_t type);

// Validate a config (pins in range etc.). Returns false with a reason if not usable.
bool dec_config_valid(const dec_config_t* cfg, const char** reason);

// Short description, e.g. "UART D1 115200 8N1"
void dec_describe(const dec_config_t* cfg, char* out, size_t len);

// Role name of a channel in this decoder ("SCL", "RX", ...) or NULL if unused
const char* dec_channel_role(const dec_config_t* cfg, int channel);

// Run the decoder over the samples (bit n of a sample = channel n). Clears the result first.
// Returns 0 on success, negative on error (out of memory, invalid configuration).
int dec_run(const dec_config_t* cfg, const uint8_t* samples, size_t n, uint32_t rate, dec_result_t* out);

// Free all annotation memory of a result
void dec_result_free(dec_result_t* res);

// Index of the first annotation in a row with end > sample (binary search)
size_t dec_row_find(const dec_row_t* row, uint32_t sample);

// Find the first index i in [from, to) where (s[i] & mask) != (ref & mask); returns `to` if there is none
size_t dec_find_change(const uint8_t* s, size_t from, size_t to, uint8_t mask, uint8_t ref);

// Format a data value according to a format and bit width
void dec_format_value(char* out, size_t len, uint32_t value, int bits, dec_fmt_t fmt);

// Internal: individual decoders
int dec_uart_run(const dec_uart_cfg_t* cfg, const uint8_t* s, size_t n, uint32_t rate, dec_result_t* out);
int dec_i2c_run(const dec_i2c_cfg_t* cfg, const uint8_t* s, size_t n, uint32_t rate, dec_result_t* out);
int dec_spi_run(const dec_spi_cfg_t* cfg, const uint8_t* s, size_t n, uint32_t rate, dec_result_t* out);

// Internal: add an annotation to a row. Returns false if out of memory / limit reached.
bool dec_add(dec_result_t* res, int row, uint32_t start, uint32_t end, dec_ann_kind_t kind, const char* text);
void dec_row_init(dec_result_t* res, int row, const char* name);

#ifdef __cplusplus
}
#endif
