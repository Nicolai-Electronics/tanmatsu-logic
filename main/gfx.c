// Display / framebuffer handling (from the template's main.c)
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "gfx.h"
#include "bsp/display.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "pax_fonts.h"
#include "pax_text.h"

static const char TAG[] = "gfx";

static pax_buf_t                  s_fb           = {0};
static size_t                     s_h_res        = 0;
static size_t                     s_v_res        = 0;
static bsp_display_color_format_t s_color_format = 0;
static bsp_display_endianness_t   s_endian       = 0;
static SemaphoreHandle_t          s_mutex        = NULL;

esp_err_t gfx_init(void) {
    s_mutex       = xSemaphoreCreateRecursiveMutex();
    esp_err_t res = bsp_display_get_parameters(&s_h_res, &s_v_res, &s_color_format, &s_endian);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to get display parameters: %d", res);
        return res;
    }

    pax_buf_type_t format = PAX_BUF_24_888RGB;
    switch (s_color_format) {
        case BSP_DISPLAY_COLOR_FORMAT_16_565RGB:
            format = PAX_BUF_16_565RGB;
            break;
        case BSP_DISPLAY_COLOR_FORMAT_24_888RGB:
            format = PAX_BUF_24_888RGB;
            break;
        case BSP_DISPLAY_COLOR_FORMAT_32_8888ARGB:
            format = PAX_BUF_32_8888ARGB;
            break;
        default:
            ESP_LOGW(TAG, "Unexpected display color format %d", s_color_format);
            break;
    }

    pax_orientation_t orientation = PAX_O_UPRIGHT;
    switch (bsp_display_get_default_rotation()) {
        case BSP_DISPLAY_ROTATION_90:
            orientation = PAX_O_ROT_CCW;
            break;
        case BSP_DISPLAY_ROTATION_180:
            orientation = PAX_O_ROT_HALF;
            break;
        case BSP_DISPLAY_ROTATION_270:
            orientation = PAX_O_ROT_CW;
            break;
        default:
            break;
    }

    if (!pax_buf_init(&s_fb, NULL, s_h_res, s_v_res, format)) {
        ESP_LOGE(TAG, "Failed to allocate framebuffer");
        return ESP_ERR_NO_MEM;
    }
    pax_buf_reversed(&s_fb, s_endian == BSP_DISPLAY_ENDIAN_BIG);
    pax_buf_set_orientation(&s_fb, orientation);
    ESP_LOGI(TAG, "Framebuffer %ux%u format %d orientation %d", (unsigned)s_h_res, (unsigned)s_v_res, format,
             orientation);
    return ESP_OK;
}

pax_buf_t* gfx_fb(void) {
    return &s_fb;
}

void gfx_blit(void) {
    esp_err_t res = bsp_display_blit(0, 0, s_h_res, s_v_res, pax_buf_get_pixels(&s_fb));
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to blit to display: %d", res);
    }
}

void gfx_lock(void) {
    if (s_mutex) xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY);
}

void gfx_unlock(void) {
    if (s_mutex) xSemaphoreGiveRecursive(s_mutex);
}

void gfx_message(const char* text) {
    gfx_lock();
    pax_background(&s_fb, 0xFF101418);
    pax_draw_text(&s_fb, 0xFFFFFFFF, pax_font_sky_mono, 18, 10, 10, text);
    gfx_blit();
    gfx_unlock();
}
