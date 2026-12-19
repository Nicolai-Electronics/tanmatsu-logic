// Status LEDs: LED A (index 4) shows the capture state
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdint.h>
#include "esp_err.h"

// Switch LEDs A and B off and start the task that keeps LED A in step with the capture state
esp_err_t status_led_init(void);

// Colour LED A shows now (0xRRGGBB), for the debug console
uint32_t status_led_a_color(void);
