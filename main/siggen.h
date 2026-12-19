// Built-in signal generator on the CATT pins (self-test / demo)
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
//  D0             : not driven (left as input for an external signal)
//  D5 SCL, D4 SDA : bit-banged I2C master (fake ACKs), writes and reads at address 0x50
//  D1             : UART TX 115200 8N1 ("Hello Tanmatsu! #n")
//  D2 CLK, D3 MOSI, D6 CS : SPI master, mode 0, 1 MHz
//  D7             : LEDC square wave (25% duty), selectable frequency
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

extern const uint32_t siggen_square_freqs[];
extern const char*    siggen_square_labels[];
extern const int      siggen_num_square_freqs;

esp_err_t siggen_start(int square_idx);
esp_err_t siggen_stop(void);
bool      siggen_is_running(void);
