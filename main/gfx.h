// Display / framebuffer handling
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "pax_gfx.h"

esp_err_t  gfx_init(void);
pax_buf_t* gfx_fb(void);
void       gfx_blit(void);
// Lock the framebuffer (rendering vs. screenshot)
void       gfx_lock(void);
void       gfx_unlock(void);
// Simple full-screen message (used during start-up)
void       gfx_message(const char* text);
