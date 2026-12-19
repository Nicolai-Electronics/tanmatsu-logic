// Storage locations: internal FAT (/int) and SD card (/sd)
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "la_config.h"

#define STORAGE_DIR_NAME "logic"
#define STORAGE_MAX_NAME 64

typedef struct {
    char     name[STORAGE_MAX_NAME];
    uint32_t size;
} storage_entry_t;

void        storage_init(void);
// SD card inserted/removed (from the BSP action event)
void        storage_sd_event(bool inserted);
bool        storage_available(la_location_t loc);
const char* storage_root(la_location_t loc);
const char* storage_location_name(la_location_t loc);
// Short status text, e.g. "mounted, 1.2 GB free" or "no card"
void        storage_status_text(la_location_t loc, char* out, size_t len);
// Directory for captures (created if needed), e.g. "/sd/logic"
esp_err_t   storage_capture_dir(la_location_t loc, char* out, size_t len);
esp_err_t   storage_free_space(la_location_t loc, uint64_t* total, uint64_t* free_bytes);
// List .sr files in the capture directory, sorted by name. Returns the number of entries.
int         storage_list(la_location_t loc, storage_entry_t* entries, int max);
// Next unused default file name, e.g. "capture_0003.sr"
void        storage_next_filename(la_location_t loc, char* out, size_t len);
