// Logic capture engine: PARLIO RX into a PSRAM ring buffer with GPIO-assisted trigger
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "la_config.h"

typedef enum {
    CAP_STATE_IDLE = 0,   // no capture running
    CAP_STATE_STARTING,   // setting up hardware
    CAP_STATE_PRETRIG,    // filling the pre-trigger part of the buffer
    CAP_STATE_ARMED,      // waiting for the trigger
    CAP_STATE_CAPTURING,  // triggered (or no trigger), capturing the remaining samples
    CAP_STATE_STOPPING,   // finishing up
    CAP_STATE_DONE,       // result available
    CAP_STATE_ERROR,      // capture failed
} capture_state_t;

typedef struct {
    uint32_t          rate_hz;
    la_clk_t          clk;
    uint32_t          depth;  // samples
    la_trigger_type_t trig_type;
    uint8_t           trig_ch;          // 0..7
    uint8_t           pretrig_percent;  // 0..100
    la_bias_t         bias;
} capture_params_t;

typedef struct {
    capture_state_t state;
    uint64_t        total;      // bytes (samples) written to the ring so far
    uint64_t        needed;     // samples needed before the capture completes (0 = unknown, waiting for trigger)
    uint32_t        ring_size;  // ring buffer size in samples
    const uint8_t*  ring;       // ring buffer base (read only completed data!)
    uint32_t        anomalies;  // DMA nodes that were not contiguous / not full
    uint32_t        overflows;  // input FIFO overflows (samples lost)
    uint8_t         levels;     // current pin levels (bit n = Dn)
    uint32_t        rate_hz;
    esp_err_t       error;
    int64_t         elapsed_us;
} capture_status_t;

typedef struct {
    const uint8_t* data;     // samples (bit n = channel n)
    size_t         n;        // number of samples
    uint32_t       rate_hz;  // sample rate
    int64_t        trigger;  // trigger sample index, or -1
    bool           valid;
    uint32_t       anomalies;  // DMA anomalies during capture (0 = good)
    uint32_t       overflows;  // input FIFO overflows during capture (0 = good, otherwise samples were lost)
    bool           loaded;     // the buffer holds (or was handed out for) a file, not a capture
} capture_result_t;

// Allocate the capture buffer and start the worker task. Call once at startup.
esp_err_t capture_init(void);

// Explicitly (re)initialize all 8 CATT pins as inputs with the given bias.
// Disables the CATT I2C bus, resets every pin, configures it as input and verifies the input path.
esp_err_t capture_init_pins(la_bias_t bias);

// GPIO number of a CATT channel (D0..D7)
int capture_channel_gpio(int channel);

// Largest supported capture depth (samples) given the allocated buffer
uint32_t capture_max_depth(void);

// Start a capture (asynchronous). Fails if a capture is already running.
esp_err_t capture_start(const capture_params_t* params);

// Request the running capture to stop (keeps what has been captured so far)
void capture_stop(void);

// Abort the capture and discard the data
void capture_abort(void);

// Current status (safe to call at any time)
void capture_get_status(capture_status_t* status);

// True if a capture is in progress
bool capture_is_running(void);

// Current state (cheaper than capture_get_status)
capture_state_t capture_get_state(void);

// Most recent result (data stays valid until the next capture or load)
const capture_result_t* capture_get_result(void);

// Read the current pin levels (bit n = Dn)
uint8_t capture_read_levels(void);

// Access to the capture buffer for loading a file. Invalidates the current result.
uint8_t* capture_get_load_buffer(size_t* capacity);

// Set the result after loading a file into the load buffer
void capture_set_loaded(size_t n, uint32_t rate_hz, int64_t trigger);

// Find the exact trigger sample in a buffer (exposed for tests). Returns -1 if not found.
int64_t capture_find_trigger(const uint8_t* data, size_t from, size_t to, uint8_t ch, la_trigger_type_t type);
