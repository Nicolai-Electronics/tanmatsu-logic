// Status LEDs
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// LED A (index 4) shows the capture state:
//   off     no capture: nothing captured yet, the capture was aborted, or a file was loaded
//   orange  waiting for the trigger (including filling the pre-trigger buffer)
//   green   capturing
//   red     the capture has stopped (or failed); its data is on screen
// LED B (index 5) is not used yet and stays off.
//
// A low priority task polls the capture state, so captures started from the debug console show up too and the
// capture worker never waits for the I2C transfer to the coprocessor. The task only talks to the coprocessor
// when the colour changes.

#include "status_led.h"
#include "bsp/led.h"
#include "capture.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char TAG[] = "status_led";

#define LED_A      4
#define LED_B      5
#define POLL_MS    50
#define TASK_STACK 3072
#define TASK_PRIO  1

// 0xRRGGBB, as bsp_led_set_pixel() takes it
#define COL_OFF    0x000000
#define COL_ORANGE 0xFF4000
#define COL_GREEN  0x00FF00
#define COL_RED    0xFF0000

static volatile uint32_t s_shown_a = COL_OFF;  // status_led_init() switches the LEDs off

static uint32_t capture_color(uint32_t shown) {
    switch (capture_get_state()) {
        case CAP_STATE_STARTING:
            return shown;  // lasts a few milliseconds: the next state picks the colour
        case CAP_STATE_PRETRIG:
        case CAP_STATE_ARMED:
            return COL_ORANGE;
        case CAP_STATE_CAPTURING:
        case CAP_STATE_STOPPING:
            return COL_GREEN;
        case CAP_STATE_DONE:
            return capture_get_result()->loaded ? COL_OFF : COL_RED;
        case CAP_STATE_ERROR:
            return COL_RED;
        default:
            return COL_OFF;
    }
}

static void led_task(void* arg) {
    for (;;) {
        uint32_t col = capture_color(s_shown_a);
        if (col != s_shown_a) {
            bsp_led_set_pixel(LED_A, col);
            if (bsp_led_send() == ESP_OK) s_shown_a = col;  // otherwise retry at the next poll
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

uint32_t status_led_a_color(void) {
    return s_shown_a;
}

esp_err_t status_led_init(void) {
    bsp_led_set_pixel(LED_A, COL_OFF);
    bsp_led_set_pixel(LED_B, COL_OFF);
    esp_err_t res = bsp_led_send();
    if (res != ESP_OK) ESP_LOGW(TAG, "Failed to switch the LEDs off: %s", esp_err_to_name(res));
    if (xTaskCreate(led_task, "status_led", TASK_STACK, NULL, TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start the LED task");
        return ESP_ERR_NO_MEM;
    }
    return res;
}
