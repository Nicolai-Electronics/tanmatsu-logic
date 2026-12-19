// Tanmatsu logic analyzer: 8 channel logic analyzer on the CATT header using the ESP32-P4 Parallel IO peripheral
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include <stdio.h>
#include "bsp/device.h"
#include "bsp/display.h"
#include "bsp/power.h"
#include "capture.h"
#include "console.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "gfx.h"
#include "la_config.h"
#include "nvs_flash.h"
#include "status_led.h"
#include "storage.h"
#include "ui.h"

static char const TAG[] = "main";

void app_main(void) {
    // Start the GPIO interrupt service (used for the capture trigger)
    gpio_install_isr_service(0);

    // Initialize the Non Volatile Storage partition
    esp_err_t res = nvs_flash_init();
    if (res == ESP_ERR_NVS_NO_FREE_PAGES || res == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        res = nvs_flash_erase();
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to erase NVS flash: %d", res);
            return;
        }
        res = nvs_flash_init();
    }
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize NVS flash: %d", res);
        return;
    }

    // Initialize the Board Support Package
    const bsp_configuration_t bsp_configuration = {
        .display =
            {
                .requested_color_format = BSP_DISPLAY_COLOR_FORMAT_24_888RGB,
                .num_fbs                = 1,
            },
    };
    res = bsp_device_initialize(&bsp_configuration);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize BSP: %d", res);
        return;
    }

    res = gfx_init();
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize graphics: %d", res);
        return;
    }
    gfx_message("Logic analyzer starting...");

    // Status LEDs (LED A follows the capture state)
    status_led_init();

    // The logic analyzer does not use the radio: keep it powered down
    bsp_power_set_radio_state(BSP_POWER_RADIO_STATE_OFF);

    // Settings and debug console
    la_settings_load();
    console_init();

    // Explicitly initialize all 8 CATT pins as logic analyzer inputs
    res = capture_init_pins((la_bias_t)g_settings.bias);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize the CATT pins: %s", esp_err_to_name(res));
    }

    // Storage: internal FAT at /int, SD card at /sd
    storage_init();

    // Capture engine (allocates the sample buffer in PSRAM)
    res = capture_init();
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize capture engine: %s", esp_err_to_name(res));
        gfx_message("Failed to initialize the capture engine (out of memory?)");
        return;
    }

    ui_run();  // never returns
}
