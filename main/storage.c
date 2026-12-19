// Storage locations: internal FAT (/int) and SD card (/sd)
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "storage.h"
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include "bsp/storage.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"

static const char TAG[] = "storage";

static const char* const        roots[LA_LOC_COUNT] = {"/sd", "/int"};
static const char* const        names[LA_LOC_COUNT] = {"SD card", "Internal"};
static const bsp_storage_type_t types[LA_LOC_COUNT] = {BSP_STORAGE_TYPE_SDCARD, BSP_STORAGE_TYPE_INTERNAL};

static void mount(la_location_t loc) {
    bsp_storage_status_t st = bsp_storage_get_status(types[loc]);
    if (st == BSP_STORAGE_STATUS_MOUNTED || st == BSP_STORAGE_STATUS_NOT_PRESENT ||
        st == BSP_STORAGE_STATUS_NOT_SUPPORTED) {
        return;
    }
    esp_err_t res = bsp_storage_mount(types[loc], roots[loc]);
    if (res != ESP_OK) {
        ESP_LOGW(TAG, "Failed to mount %s at %s: %s", names[loc], roots[loc], esp_err_to_name(res));
    }
}

void storage_init(void) {
    mount(LA_LOC_INT);
    mount(LA_LOC_SD);
}

void storage_sd_event(bool inserted) {
    if (inserted) {
        mount(LA_LOC_SD);
    } else {
        bsp_storage_unmount(BSP_STORAGE_TYPE_SDCARD);
    }
}

bool storage_available(la_location_t loc) {
    bool mounted = false;
    return loc < LA_LOC_COUNT && bsp_storage_get_mounted(types[loc], &mounted) == ESP_OK && mounted;
}

const char* storage_root(la_location_t loc) {
    return roots[loc % LA_LOC_COUNT];
}

const char* storage_location_name(la_location_t loc) {
    return names[loc % LA_LOC_COUNT];
}

esp_err_t storage_free_space(la_location_t loc, uint64_t* total, uint64_t* free_bytes) {
    if (!storage_available(loc)) return ESP_ERR_INVALID_STATE;
    uint64_t  t = 0, f = 0;
    esp_err_t res = esp_vfs_fat_info(roots[loc], &t, &f);
    if (total) *total = t;
    if (free_bytes) *free_bytes = f;
    return res;
}

static void format_bytes(char* out, size_t len, uint64_t b) {
    if (b >= 1024ULL * 1024 * 1024)
        snprintf(out, len, "%.1f GB", b / (1024.0 * 1024 * 1024));
    else if (b >= 1024 * 1024)
        snprintf(out, len, "%.1f MB", b / (1024.0 * 1024));
    else
        snprintf(out, len, "%.0f kB", b / 1024.0);
}

void storage_status_text(la_location_t loc, char* out, size_t len) {
    bsp_storage_status_t st = bsp_storage_get_status(types[loc]);
    switch (st) {
        case BSP_STORAGE_STATUS_MOUNTED: {
            uint64_t total = 0, fr = 0;
            char     buf[16];
            if (storage_free_space(loc, &total, &fr) == ESP_OK) {
                format_bytes(buf, sizeof(buf), fr);
                snprintf(out, len, "%s free", buf);
            } else {
                snprintf(out, len, "mounted");
            }
            break;
        }
        case BSP_STORAGE_STATUS_NOT_PRESENT:
            snprintf(out, len, loc == LA_LOC_SD ? "no card" : "not present");
            break;
        case BSP_STORAGE_STATUS_NOT_MOUNTED:
            snprintf(out, len, "not mounted");
            break;
        case BSP_STORAGE_STATUS_ERROR:
            snprintf(out, len, "error");
            break;
        default:
            snprintf(out, len, "not supported");
            break;
    }
}

esp_err_t storage_capture_dir(la_location_t loc, char* out, size_t len) {
    if (!storage_available(loc)) return ESP_ERR_INVALID_STATE;
    snprintf(out, len, "%s/%s", roots[loc], STORAGE_DIR_NAME);
    struct stat st;
    if (stat(out, &st) == 0) {
        return S_ISDIR(st.st_mode) ? ESP_OK : ESP_FAIL;
    }
    if (mkdir(out, 0775) != 0) {
        ESP_LOGE(TAG, "mkdir %s failed: %d", out, errno);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static bool has_sr_ext(const char* name) {
    size_t l = strlen(name);
    return l > 3 && strcasecmp(name + l - 3, ".sr") == 0;
}

static int cmp_entries(const void* a, const void* b) {
    return strcasecmp(((const storage_entry_t*)a)->name, ((const storage_entry_t*)b)->name);
}

int storage_list(la_location_t loc, storage_entry_t* entries, int max) {
    char dir[48];
    if (storage_capture_dir(loc, dir, sizeof(dir)) != ESP_OK) return 0;
    DIR* d = opendir(dir);
    if (!d) return 0;
    int            n = 0;
    struct dirent* e;
    while ((e = readdir(d)) != NULL && n < max) {
        if (e->d_type == DT_DIR || !has_sr_ext(e->d_name) || strlen(e->d_name) >= STORAGE_MAX_NAME) continue;
        memcpy(entries[n].name, e->d_name, strlen(e->d_name) + 1);
        char        path[320];
        struct stat st;
        snprintf(path, sizeof(path), "%s/%s", dir, e->d_name);
        entries[n].size = (stat(path, &st) == 0) ? (uint32_t)st.st_size : 0;
        n++;
    }
    closedir(d);
    qsort(entries, n, sizeof(storage_entry_t), cmp_entries);
    return n;
}

void storage_next_filename(la_location_t loc, char* out, size_t len) {
    char dir[48];
    int  max_num = 0;
    if (storage_capture_dir(loc, dir, sizeof(dir)) == ESP_OK) {
        DIR* d = opendir(dir);
        if (d) {
            struct dirent* e;
            while ((e = readdir(d)) != NULL) {
                int num = 0;
                if (sscanf(e->d_name, "capture_%d.sr", &num) == 1 && num > max_num) max_num = num;
            }
            closedir(d);
        }
    }
    snprintf(out, len, "capture_%04d.sr", max_num + 1);
}
