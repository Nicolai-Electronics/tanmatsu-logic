// USB serial debug console: key injection, screenshots, capture diagnostics
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include "esp_err.h"

typedef void (*console_cmd_fn_t)(int argc, char** argv);

esp_err_t console_init(void);
void      console_add_command(const char* name, const char* help, console_cmd_fn_t fn);
