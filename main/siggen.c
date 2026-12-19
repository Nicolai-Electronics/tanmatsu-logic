// Built-in signal generator on the CATT pins (self-test / demo)
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
#include "siggen.h"
#include <stdio.h>
#include <string.h>
#include "capture.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "la_config.h"

static const char TAG[] = "siggen";

// 1538461 Hz = 80 MHz / 52 exactly (2-bit LEDC resolution, divider 13). Its period (104 samples at 160 MS/s, 52 at
// 80 MS/s) does not divide the 4032-byte DMA node size, so a lost or repeated node shows up as a wrong period.
const uint32_t siggen_square_freqs[]   = {1000, 10000, 100000, 1000000, 1538461, 10000000};
const char*    siggen_square_labels[]  = {"1 kHz", "10 kHz", "100 kHz", "1 MHz", "1.54 MHz", "10 MHz"};
const int      siggen_num_square_freqs = sizeof(siggen_square_freqs) / sizeof(siggen_square_freqs[0]);

#define UART_FAST   UART_NUM_1
#define SPI_HOST_ID SPI2_HOST
#define I2C_HALF_US 5  // ~100 kHz
#define I2C_ADDR    0x50

static TaskHandle_t        s_task    = NULL;
static volatile bool       s_running = false;
static volatile bool       s_quit    = false;
static spi_device_handle_t s_spi     = NULL;
static bool                s_spi_bus = false;
static gpio_num_t          s_scl, s_sda;

// ----- Bit-banged I2C master with fake ACKs (open drain, internal pull-ups) -----

static inline void scl_set(int v) {
    gpio_set_level(s_scl, v);
}
static inline void sda_set(int v) {
    gpio_set_level(s_sda, v);
}
static inline void dly(void) {
    esp_rom_delay_us(I2C_HALF_US);
}

static void i2c_start(void) {
    sda_set(1);
    scl_set(1);
    dly();
    sda_set(0);
    dly();
    scl_set(0);
    dly();
}

static void i2c_stop(void) {
    sda_set(0);
    dly();
    scl_set(1);
    dly();
    sda_set(1);
    dly();
}

static void i2c_bit(int b) {
    sda_set(b);
    dly();
    scl_set(1);
    dly();
    scl_set(0);
}

static void i2c_byte(uint8_t v, bool ack) {
    for (int i = 7; i >= 0; i--) {
        i2c_bit((v >> i) & 1);
    }
    i2c_bit(ack ? 0 : 1);
}

static void i2c_transaction(uint8_t counter) {
    // Write register 0x10 = counter, 0xA5; repeated start; read 2 bytes (last one NACKed)
    i2c_start();
    i2c_byte(I2C_ADDR << 1, true);
    i2c_byte(0x10, true);
    i2c_byte(counter, true);
    i2c_byte(0xA5, true);
    i2c_start();  // repeated start
    i2c_byte((I2C_ADDR << 1) | 1, true);
    i2c_byte(0x3C, true);
    i2c_byte(counter ^ 0xFF, false);
    i2c_stop();
}

// ----- Generator task -----

static void siggen_task(void* arg) {
    uint32_t n = 0;
    while (!s_quit) {
        char line[48];
        int  len = snprintf(line, sizeof(line), "Hello Tanmatsu! #%lu\r\n", (unsigned long)n);
        uart_write_bytes(UART_FAST, line, len);

        uint8_t           tx[4] = {0x9F, (uint8_t)n, 0x55, 0xAA};
        spi_transaction_t t     = {
            .length    = 8 * sizeof(tx),
            .tx_buffer = tx,
        };
        spi_device_transmit(s_spi, &t);

        i2c_transaction((uint8_t)n);

        n++;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

// ----- Start / stop -----

static esp_err_t setup_square(int idx) {
    uint32_t freq = siggen_square_freqs[idx];
    uint32_t bits = ledc_find_suitable_duty_resolution(80000000, freq);
    if (bits > 10) {
        bits = 10;
    }
    if (bits < 2) {
        bits = 2;
    }
    ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = bits,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = freq,
        .clk_cfg         = LEDC_USE_PLL_DIV_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "ledc timer");
    ledc_channel_config_t ccfg = {
        .gpio_num   = capture_channel_gpio(7),
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .duty       = (1u << bits) / 4,  // 25 % duty
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "ledc channel");
    return ESP_OK;
}

static esp_err_t setup_uart(uart_port_t port, int gpio, int baud) {
    uart_config_t cfg = {
        .baud_rate  = baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(port, 256, 512, 0, NULL, 0), TAG, "uart install");
    ESP_RETURN_ON_ERROR(uart_param_config(port, &cfg), TAG, "uart config");
    ESP_RETURN_ON_ERROR(uart_set_pin(port, gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE), TAG,
                        "uart pins");
    return ESP_OK;
}

esp_err_t siggen_start(int square_idx) {
    if (s_running) {
        siggen_stop();
    }
    if (square_idx < 0 || square_idx >= siggen_num_square_freqs) {
        square_idx = 0;
    }

    // Explicit initialization of all 8 CATT pins first (reset + input), then the generator functions on top
    ESP_RETURN_ON_ERROR(capture_init_pins(LA_BIAS_NONE), TAG, "pin init");

    // D0 is never driven: it is left as an input for external signals.
    // I2C (bit-banged, open drain with pull-ups) on D5 (SCL) and D4 (SDA)
    s_scl                 = capture_channel_gpio(5);
    s_sda                 = capture_channel_gpio(4);
    gpio_config_t i2c_cfg = {
        .pin_bit_mask = BIT64(s_scl) | BIT64(s_sda),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&i2c_cfg), TAG, "i2c pins");
    gpio_set_level(s_scl, 1);
    gpio_set_level(s_sda, 1);

    // UART on D1
    esp_err_t res = setup_uart(UART_FAST, capture_channel_gpio(1), 115200);

    // SPI master on D2 (CLK), D3 (MOSI), D6 (CS)
    if (res == ESP_OK) {
        spi_bus_config_t bus = {
            .mosi_io_num     = capture_channel_gpio(3),
            .miso_io_num     = -1,
            .sclk_io_num     = capture_channel_gpio(2),
            .quadwp_io_num   = -1,
            .quadhd_io_num   = -1,
            .max_transfer_sz = 64,
        };
        res = spi_bus_initialize(SPI_HOST_ID, &bus, SPI_DMA_DISABLED);
        if (res == ESP_OK) {
            s_spi_bus                         = true;
            spi_device_interface_config_t dev = {
                .mode           = 0,
                .clock_speed_hz = 1000000,
                .spics_io_num   = capture_channel_gpio(6),
                .queue_size     = 1,
            };
            res = spi_bus_add_device(SPI_HOST_ID, &dev, &s_spi);
        }
    }

    // Square wave on D7
    if (res == ESP_OK) {
        res = setup_square(square_idx);
    }

    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Signal generator setup failed: %s", esp_err_to_name(res));
        siggen_stop();
        return res;
    }

    // Peripherals routed outputs through the GPIO matrix: make sure every pad also has its input enabled so
    // that the capture can read the generated signals back
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        gpio_input_enable(capture_channel_gpio(ch));
    }

    s_quit    = false;
    s_running = true;
    xTaskCreatePinnedToCore(siggen_task, "siggen", 4096, NULL, 3, &s_task, 0);
    ESP_LOGI(TAG, "Signal generator running (D7 square wave %s)", siggen_square_labels[square_idx]);
    return ESP_OK;
}

esp_err_t siggen_stop(void) {
    if (s_task) {
        s_quit = true;
        for (int i = 0; i < 50 && s_task; i++) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    if (s_spi) {
        spi_bus_remove_device(s_spi);
        s_spi = NULL;
    }
    if (s_spi_bus) {
        spi_bus_free(SPI_HOST_ID);
        s_spi_bus = false;
    }
    if (uart_is_driver_installed(UART_FAST)) {
        uart_driver_delete(UART_FAST);
    }
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    s_running = false;

    // Return all 8 pins to plain inputs
    esp_err_t res = capture_init_pins((la_bias_t)g_settings.bias);
    ESP_LOGI(TAG, "Signal generator stopped");
    return res;
}

bool siggen_is_running(void) {
    return s_running;
}
