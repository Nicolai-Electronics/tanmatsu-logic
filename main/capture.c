// Logic capture engine: PARLIO RX into a PSRAM ring buffer with GPIO-assisted trigger
// SPDX-FileCopyrightText: 2027 Nicolai Electronics
// SPDX-License-Identifier: MIT
//
// The PARLIO RX unit samples the 8 CATT pins with its internal clock and its GDMA channel writes the samples
// (one byte per sample, bit n = Dn) into a large ring buffer in PSRAM using an "infinite" receive transaction.
// Every completed DMA node (4032 bytes) generates a callback which keeps track of the stream position. The
// trigger is detected by a GPIO interrupt on the trigger pin, which gives the trigger position with node
// granularity; the exact trigger sample is found afterwards by searching the captured data.

#include "capture.h"
#include <inttypes.h>
#include <string.h>
#include "bsp/catt.h"
#include "driver/gpio.h"
#include "driver/parlio_rx.h"
#include "esp_cache.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "hal/axi_icm_ll.h"
#include "hal/gpio_ll.h"
#include "hal/parlio_ll.h"
#include "siggen.h"
#include "soc/axi_dma_struct.h"

static const char TAG[] = "capture";

#define AXI_DMA_PERI_PARLIO 3         // AXI-GDMA peripheral selection for the PARLIO
#define DMA_PREFETCH        2         // descriptors the GDMA fetches ahead of the one it fills
#define NODE_SIZE        (4095 - 63)  // max 64-byte aligned DMA node size (DMA_DESCRIPTOR_BUFFER_MAX_SIZE_64B_ALIGNED)
#define EOF_LEN          (16 * NODE_SIZE)   // hardware frame length, whole nodes
#define RING_SLACK_NODES 8                  // extra ring space beyond the depth
#define MIN_RING_NODES   1024               // 4 MB: 26 ms at 160 MS/s
#define BUF_ALIGN        64                 // L1/L2 cache line size
#define PSRAM_RESERVE    (5 * 1024 * 1024)  // PSRAM kept free for annotations, summaries, files, ...
#define MAX_BUFFER_SIZE  (24u * 1024u * 1024u + RING_SLACK_NODES * NODE_SIZE + NODE_SIZE)
#define MOUNT_CFG_SIZE   16  // sizeof(gdma_buffer_mount_config_t), allocated as a VLA by the driver

_Static_assert(NODE_SIZE == 4032, "unexpected DMA node size");
_Static_assert(EOF_LEN <= 0xFFFF, "EOF length exceeds PARLIO frame limit");

// Worker task events
#define EVT_START (1u << 0)
#define EVT_STOP  (1u << 1)
#define EVT_ABORT (1u << 2)
#define EVT_ARM   (1u << 3)
#define EVT_DONE  (1u << 4)

typedef struct {
    // Static resources
    uint8_t*     buf;
    size_t       buf_size;
    TaskHandle_t worker;
    gpio_num_t   gpio[LA_NUM_CHANNELS];
    bool         pins_valid;

    // Per-capture hardware
    parlio_rx_unit_handle_t      unit;
    parlio_rx_delimiter_handle_t deli;
    capture_params_t             params;
    gpio_num_t                   trig_gpio;
    bool                         trig_isr_added;

    // Ring state (shared with ISRs, protected by lock)
    uint32_t                 ring_size;
    uint32_t                 expect_off;     // ring offset at which the next DMA node should start
    volatile uint64_t        total;          // samples written
    uint64_t                 stop_target;    // stop when total reaches this (0 = not yet known)
    uint64_t                 arm_at;         // arm the trigger when total reaches this
    uint64_t                 arm_total;      // total at the moment the trigger was armed
    uint64_t                 trig_coarse;    // total at the moment the trigger interrupt fired
    uint32_t                 pre, post;      // samples before / after the trigger
    volatile bool            stopped;        // reception stopped by ISR
    bool                     arm_requested;  // ISR asked the worker to arm the trigger
    bool                     triggered;
    volatile uint32_t        anomalies;
    volatile uint32_t        overflows;  // PARLIO RX FIFO overflows seen (samples were lost)
    volatile capture_state_t state;
    uint32_t                 gdma_awqos;  // AXI-GDMA write priority before the capture

    // DMA position from the hardware: the node callbacks can't be counted, because the GDMA "node done" interrupts
    // coalesce when their latency exceeds one node time (25 us at 160 MS/s). Instead the index of the descriptor
    // the GDMA is filling is read from the channel registers.
    int       dma_ch;       // AXI-GDMA RX channel used by the PARLIO (-1: unknown, count callbacks instead)
    uint32_t  desc_base;    // address of descriptor 0
    uint32_t  desc_stride;  // distance between descriptors
    uint32_t  num_nodes;    // descriptors (= nodes) in the ring
    uint32_t  hw_node;      // node index the DMA was filling at the last update
    esp_err_t error;
    int64_t   start_us;
    int64_t   end_us;

    capture_result_t result;
} capture_ctx_t;

static capture_ctx_t s      = {0};
static portMUX_TYPE  s_lock = portMUX_INITIALIZER_UNLOCKED;

static inline uint64_t align_up_u64(uint64_t v, uint64_t a) {
    return ((v + a - 1) / a) * a;
}

// ---------------------------------------------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------------------------------------------

static esp_err_t lookup_pins(void) {
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        gpio_num_t g = bsp_catt_get_gpio((catt_pin_num_t)(CATT_PIN_D0 + ch));
        if (g == GPIO_NUM_NC || !GPIO_IS_VALID_GPIO(g)) {
            ESP_LOGE(TAG, "CATT pin D%d has no valid GPIO (%d)", ch, (int)g);
            return ESP_ERR_INVALID_STATE;
        }
        s.gpio[ch] = g;
    }
    s.pins_valid = true;
    return ESP_OK;
}

int capture_channel_gpio(int channel) {
    if (channel < 0 || channel >= LA_NUM_CHANNELS || !s.pins_valid) {
        return -1;
    }
    return s.gpio[channel];
}

esp_err_t capture_init_pins(la_bias_t bias) {
    ESP_RETURN_ON_ERROR(lookup_pins(), TAG, "pin lookup failed");

    // Release D0/D4 from the CATT I2C bus
    bool i2c_enabled = false;
    if (bsp_catt_get_i2c_enabled(&i2c_enabled) == ESP_OK && i2c_enabled) {
        esp_err_t res = bsp_catt_set_i2c_enabled(false);
        if (res != ESP_OK) {
            ESP_LOGW(TAG, "Failed to disable the CATT I2C bus: %s", esp_err_to_name(res));
        }
    }

    // Reset every pin individually: GPIO function in the IO MUX, output and matrix routing detached, no interrupt
    uint64_t mask = 0;
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        ESP_RETURN_ON_ERROR(gpio_reset_pin(s.gpio[ch]), TAG, "reset of D%d (GPIO%d) failed", ch, s.gpio[ch]);
        mask |= BIT64(s.gpio[ch]);
    }

    // Configure all 8 pins as inputs with the requested bias
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = (bias == LA_BIAS_PULLUP) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = (bias == LA_BIAS_PULLDOWN) ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&cfg), TAG, "gpio_config failed");

    // Verify the result
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        gpio_io_config_t io = {0};
        if (gpio_get_io_config(s.gpio[ch], &io) == ESP_OK) {
            if (!io.ie || io.oe) {
                ESP_LOGE(TAG, "D%d (GPIO%d) not configured as input (ie=%d oe=%d)", ch, s.gpio[ch], io.ie, io.oe);
                return ESP_FAIL;
            }
        }
    }
    ESP_LOGI(TAG, "CATT pins initialized as inputs (bias: %s): D0=%d D1=%d D2=%d D3=%d D4=%d D5=%d D6=%d D7=%d",
             la_bias_names[bias], s.gpio[0], s.gpio[1], s.gpio[2], s.gpio[3], s.gpio[4], s.gpio[5], s.gpio[6],
             s.gpio[7]);
    return ESP_OK;
}

uint8_t capture_read_levels(void) {
    if (!s.pins_valid) {
        return 0;
    }
    uint8_t v = 0;
    for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
        if (gpio_get_level(s.gpio[ch])) {
            v |= (1 << ch);
        }
    }
    return v;
}

// ---------------------------------------------------------------------------------------------------------------
// ISRs
// ---------------------------------------------------------------------------------------------------------------

// Advance s.total to the hardware DMA position: all nodes before the one being filled are complete.
// Call with s_lock held. Only valid while the ISR runs at least once per ring cycle (the ring is >= 26 ms).
static inline void IRAM_ATTR update_position(void) {
    // The GDMA prefetches two descriptors: the register holds the descriptor after the next one (one ahead for a
    // moment after a node completes, which undercounts by a node: safe).
    uint32_t addr = AXI_DMA.in[s.dma_ch].conf.in_dscr.inlink_dscr_chn;
    uint32_t node = (addr - s.desc_base) / s.desc_stride;
    if (addr < s.desc_base || node >= s.num_nodes) {
        return;  // not pointing into our ring (yet)
    }
    node            = (node >= DMA_PREFETCH) ? node - DMA_PREFETCH : node + s.num_nodes - DMA_PREFETCH;
    uint32_t delta  = (node >= s.hw_node) ? node - s.hw_node : node + s.num_nodes - s.hw_node;
    s.total        += (uint64_t)delta * NODE_SIZE;
    s.hw_node       = node;
}

// Called for completed DMA nodes (on core 1); several nodes may have completed per call
static bool IRAM_ATTR on_partial_receive(parlio_rx_unit_handle_t unit, const parlio_rx_event_data_t* edata,
                                         void* user_data) {
    uint32_t notify = 0;
    portENTER_CRITICAL_ISR(&s_lock);
    if (!s.stopped) {
        if (PARL_IO.int_raw.rx_fifo_wovf_int_raw) {
            s.overflows++;
            PARL_IO.int_clr.rx_fifo_wovf_int_clr = 1;
        }
        if (s.dma_ch >= 0) {
            update_position();
        } else {
            // Fallback: count the callbacks (wrong when interrupts coalesce, see update_position)
            uint32_t off = (uint32_t)((uint8_t*)edata->data - s.buf);
            if (off != s.expect_off || edata->recv_bytes != NODE_SIZE) {
                s.anomalies++;
            }
            s.total      += edata->recv_bytes;
            s.expect_off  = off + edata->recv_bytes;
            if (s.expect_off >= s.ring_size) {
                s.expect_off = 0;
            }
        }
        if (s.state == CAP_STATE_PRETRIG && !s.arm_requested && s.total >= s.arm_at) {
            s.arm_requested  = true;
            notify          |= EVT_ARM;
        }
        if (s.stop_target != 0 && s.total >= s.stop_target) {
            parlio_ll_rx_start_soft_recv(&PARL_IO, false);  // stop sampling immediately
            s.stopped  = true;
            notify    |= EVT_DONE;
        }
    }
    portEXIT_CRITICAL_ISR(&s_lock);

    BaseType_t woken = pdFALSE;
    if (notify && s.worker) {
        xTaskNotifyFromISR(s.worker, notify, eSetBits, &woken);
    }
    return woken == pdTRUE;
}

// Called from the GPIO ISR service (core 0) when the trigger condition occurs
static void IRAM_ATTR on_trigger(void* arg) {
    gpio_ll_intr_disable(&GPIO, s.trig_gpio);
    portENTER_CRITICAL_ISR(&s_lock);
    if (s.state == CAP_STATE_ARMED && !s.stopped) {
        if (s.dma_ch >= 0) {
            update_position();
        }
        s.trig_coarse = s.total;
        s.stop_target = align_up_u64(s.trig_coarse + NODE_SIZE + s.post, NODE_SIZE);
        s.triggered   = true;
        s.state       = CAP_STATE_CAPTURING;
    }
    portEXIT_CRITICAL_ISR(&s_lock);
}

// ---------------------------------------------------------------------------------------------------------------
// Trigger search and buffer handling
// ---------------------------------------------------------------------------------------------------------------

int64_t capture_find_trigger(const uint8_t* data, size_t from, size_t to, uint8_t ch, la_trigger_type_t type) {
    uint8_t mask = 1 << ch;
    if (from >= to) {
        return -1;
    }
    switch (type) {
        case LA_TRIG_HIGH:
        case LA_TRIG_LOW: {
            uint8_t want = (type == LA_TRIG_HIGH) ? mask : 0;
            for (size_t i = from; i < to; i++) {
                if ((data[i] & mask) == want) {
                    return i;
                }
            }
            return -1;
        }
        case LA_TRIG_RISING:
        case LA_TRIG_FALLING:
        case LA_TRIG_ANY_EDGE: {
            if (from == 0) {
                from = 1;
            }
            for (size_t i = from; i < to; i++) {
                uint8_t prev = data[i - 1] & mask;
                uint8_t cur  = data[i] & mask;
                if (prev == cur) {
                    continue;
                }
                if (type == LA_TRIG_ANY_EDGE || (type == LA_TRIG_RISING && cur) || (type == LA_TRIG_FALLING && !cur)) {
                    return i;
                }
            }
            return -1;
        }
        default:
            return -1;
    }
}

static void reverse_u64(uint64_t* a, size_t lo, size_t hi) {
    while (lo + 1 < hi) {
        hi--;
        uint64_t t = a[lo];
        a[lo]      = a[hi];
        a[hi]      = t;
        lo++;
    }
}

// Rotate the first `size` bytes of buf left by k bytes (k and size multiples of 8)
static void rotate_left(uint8_t* buf, size_t size, size_t k) {
    size_t    n  = size / 8;
    size_t    kw = k / 8;
    uint64_t* a  = (uint64_t*)buf;
    if (kw == 0 || kw >= n) {
        return;
    }
    reverse_u64(a, 0, kw);
    reverse_u64(a, kw, n);
    reverse_u64(a, 0, n);
}

// ---------------------------------------------------------------------------------------------------------------
// Worker task: hardware setup/teardown (stack in PSRAM, large enough for the driver's mount VLA)
// ---------------------------------------------------------------------------------------------------------------

static void set_state(capture_state_t st) {
    portENTER_CRITICAL(&s_lock);
    s.state = st;
    portEXIT_CRITICAL(&s_lock);
}

static void hw_teardown(void) {
    if (s.trig_isr_added) {
        gpio_intr_disable(s.trig_gpio);
        gpio_set_intr_type(s.trig_gpio, GPIO_INTR_DISABLE);
        gpio_isr_handler_remove(s.trig_gpio);
        s.trig_isr_added = false;
    }
    if (s.unit) {
        if (s.deli) {
            parlio_rx_soft_delimiter_start_stop(s.unit, s.deli, false);
        }
        parlio_rx_unit_disable(s.unit);
    }
    if (s.deli) {
        parlio_del_rx_delimiter(s.deli);
        s.deli = NULL;
    }
    if (s.unit) {
        parlio_del_rx_unit(s.unit);
        s.unit = NULL;
    }
    if (s.gdma_awqos != UINT32_MAX) {
        axi_icm_ll_set_gdma_qos_arbiter_prio(s.gdma_awqos, AXI_ICM.mst_arqos_reg0.reg_axi_pdma_int_arqos);
        s.gdma_awqos = UINT32_MAX;
    }
}

// Find the AXI-GDMA RX channel the driver connected to the PARLIO and the layout of its descriptor ring. The
// descriptors are checked against the ring buffer, so that a different driver layout falls back to counting.
static void find_dma_channel(void) {
    typedef struct {
        uint32_t    dw0;
        uint8_t*    buffer;
        const void* next;
    } desc_t;
    uint32_t nodes = s.ring_size / NODE_SIZE;
    for (int ch = 0; ch < 3; ch++) {
        if (AXI_DMA.in[ch].conf.in_peri_sel.peri_in_sel_chn != AXI_DMA_PERI_PARLIO) {
            continue;
        }
        const desc_t* d0 = (const desc_t*)AXI_DMA.in[ch].conf.in_link2.inlink_addr_chn;
        if (!esp_ptr_internal(d0) || d0->buffer != s.buf || (uint32_t)d0->next <= (uint32_t)d0) {
            continue;
        }
        uint32_t      stride = (uint32_t)d0->next - (uint32_t)d0;
        const desc_t* last   = (const desc_t*)((uint32_t)d0 + (nodes - 1) * stride);
        if (last->next != d0 || last->buffer != s.buf + (nodes - 1) * NODE_SIZE) {
            continue;
        }
        s.desc_base   = (uint32_t)d0;
        s.desc_stride = stride;
        s.num_nodes   = nodes;
        s.hw_node     = 0;
        s.dma_ch      = ch;
        ESP_LOGD(TAG, "DMA channel %d, %" PRIu32 " descriptors at 0x%08" PRIx32 " stride %" PRIu32, ch, nodes,
                 s.desc_base, stride);
        return;
    }
    ESP_LOGW(TAG, "PARLIO DMA channel not found, counting DMA callbacks (position may drift at high rates)");
}

static esp_err_t hw_start(void) {
    const capture_params_t* p = &s.params;

    // The PARLIO FIFO is small: at 160 MS/s it overflows when the DMA waits for PSRAM for more than about a
    // microsecond. Give the AXI-GDMA (PARLIO) writes the highest priority on the AXI interconnect while capturing.
    // (This reduces, but doesn't prevent, overflows when the CPU or DMA2D hammer PSRAM, e.g. while the UI draws.)
    if (s.gdma_awqos == UINT32_MAX) {
        s.gdma_awqos = AXI_ICM.mst_awqos_reg0.reg_pdma_int_awqos;
        axi_icm_ll_set_gdma_qos_arbiter_prio(15, AXI_ICM.mst_arqos_reg0.reg_axi_pdma_int_arqos);
    }

    // Pins: explicit initialization, unless the signal generator drives them (it initialized them itself)
    if (siggen_is_running()) {
        ESP_RETURN_ON_ERROR(lookup_pins(), TAG, "pin lookup failed");
        for (int ch = 0; ch < LA_NUM_CHANNELS; ch++) {
            gpio_input_enable(s.gpio[ch]);
        }
    } else {
        ESP_RETURN_ON_ERROR(capture_init_pins(p->bias), TAG, "pin init failed");
    }

    // Ring buffer size
    uint64_t ring = align_up_u64(p->depth, NODE_SIZE) + RING_SLACK_NODES * NODE_SIZE;
    ESP_RETURN_ON_FALSE(ring <= s.buf_size, ESP_ERR_NO_MEM, TAG, "depth too large for buffer");
    if (ring < MIN_RING_NODES * NODE_SIZE) {
        ring = MIN_RING_NODES * NODE_SIZE;  // long enough that the position can't alias (see update_position)
        if (ring > s.buf_size) {
            ring = s.buf_size;
        }
    }
    s.ring_size = (uint32_t)ring;

    // PARLIO RX unit
    parlio_rx_unit_config_t cfg = {
        .trans_queue_depth = 1,
        .max_recv_size     = s.ring_size,
        .dma_burst_size    = 64,
        .data_width        = LA_NUM_CHANNELS,
        .clk_src           = (p->clk == LA_CLK_XTAL) ? PARLIO_CLK_SRC_XTAL : PARLIO_CLK_SRC_PLL_F160M,
        .ext_clk_freq_hz   = 0,
        .exp_clk_freq_hz   = p->rate_hz,
        .clk_in_gpio_num   = GPIO_NUM_NC,
        .clk_out_gpio_num  = GPIO_NUM_NC,
        .valid_gpio_num    = GPIO_NUM_NC,
        .flags =
            {
                .free_clk    = 1,
                .clk_gate_en = 0,
                .allow_pd    = 0,
            },
    };
    for (int i = 0; i < PARLIO_RX_UNIT_MAX_DATA_WIDTH; i++) {
        cfg.data_gpio_nums[i] = (i < LA_NUM_CHANNELS) ? s.gpio[i] : GPIO_NUM_NC;
    }
    ESP_RETURN_ON_ERROR(parlio_new_rx_unit(&cfg, &s.unit), TAG, "parlio_new_rx_unit failed (ring %" PRIu32 ")",
                        s.ring_size);

    parlio_rx_event_callbacks_t cbs = {
        .on_partial_receive = on_partial_receive,
    };
    ESP_RETURN_ON_ERROR(parlio_rx_unit_register_event_callbacks(s.unit, &cbs, NULL), TAG, "callbacks failed");

    parlio_rx_soft_delimiter_config_t dcfg = {
        .sample_edge    = PARLIO_SAMPLE_EDGE_POS,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
        .eof_data_len   = EOF_LEN,
        .timeout_ticks  = 0,
    };
    ESP_RETURN_ON_ERROR(parlio_new_rx_soft_delimiter(&dcfg, &s.deli), TAG, "delimiter failed");

    // Drop (possibly dirty) cached lines of the ring so that no stale write-back can corrupt DMA data
    ESP_RETURN_ON_ERROR(esp_cache_msync(s.buf, s.ring_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C), TAG, "cache sync failed");

    // Ring state
    uint32_t pre = 0, post = p->depth;
    if (p->trig_type != LA_TRIG_NONE) {
        pre  = (uint32_t)(((uint64_t)p->depth * p->pretrig_percent) / 100);
        post = p->depth - pre;
    }
    portENTER_CRITICAL(&s_lock);
    s.expect_off    = 0;
    s.total         = 0;
    s.anomalies     = 0;
    s.overflows     = 0;
    s.dma_ch        = -1;
    s.hw_node       = 0;
    s.stopped       = false;
    s.arm_requested = false;
    s.triggered     = false;
    s.pre           = pre;
    s.post          = post;
    s.arm_at        = pre;
    s.arm_total     = 0;
    s.trig_coarse   = 0;
    if (p->trig_type == LA_TRIG_NONE) {
        s.stop_target = align_up_u64(p->depth, NODE_SIZE);
        s.state       = CAP_STATE_CAPTURING;
    } else {
        s.stop_target = 0;
        s.state       = CAP_STATE_PRETRIG;
    }
    portEXIT_CRITICAL(&s_lock);

    // Trigger GPIO interrupt handler (not enabled until armed)
    if (p->trig_type != LA_TRIG_NONE) {
        s.trig_gpio = s.gpio[p->trig_ch];
        gpio_intr_disable(s.trig_gpio);
        gpio_set_intr_type(s.trig_gpio, GPIO_INTR_DISABLE);
        ESP_RETURN_ON_ERROR(gpio_isr_handler_add(s.trig_gpio, on_trigger, NULL), TAG, "trigger isr failed");
        s.trig_isr_added = true;
    }

    // Start receiving: queue the DMA transaction first, then open the soft delimiter. (The other way around the
    // PARLIO samples into its FIFO before the DMA runs, which overflows it and corrupts the first samples.)
    ESP_RETURN_ON_ERROR(parlio_rx_unit_enable(s.unit, true), TAG, "enable failed");
    parlio_receive_config_t rcfg = {
        .delimiter = s.deli,
        .flags =
            {
                .partial_rx_en  = 1,
                .indirect_mount = 0,
            },
    };
    ESP_RETURN_ON_ERROR(parlio_rx_unit_receive(s.unit, s.buf, s.ring_size, &rcfg), TAG, "receive failed");
    PARL_IO.int_clr.rx_fifo_wovf_int_clr = 1;
    find_dma_channel();
    s.start_us = esp_timer_get_time();
    ESP_RETURN_ON_ERROR(parlio_rx_soft_delimiter_start_stop(s.unit, s.deli, true), TAG, "delimiter start failed");

    ESP_LOGI(TAG,
             "Capture started: %" PRIu32 " Hz, depth %" PRIu32 ", ring %" PRIu32 ", trigger %s on D%u (pre %" PRIu32
             ")",
             p->rate_hz, p->depth, s.ring_size, la_trigger_names[p->trig_type], p->trig_ch, pre);
    return ESP_OK;
}

static void arm_trigger(void) {
    static const gpio_int_type_t types[LA_TRIG_COUNT] = {
        [LA_TRIG_NONE] = GPIO_INTR_DISABLE,    [LA_TRIG_RISING] = GPIO_INTR_POSEDGE,
        [LA_TRIG_FALLING] = GPIO_INTR_NEGEDGE, [LA_TRIG_ANY_EDGE] = GPIO_INTR_ANYEDGE,
        [LA_TRIG_HIGH] = GPIO_INTR_HIGH_LEVEL, [LA_TRIG_LOW] = GPIO_INTR_LOW_LEVEL,
    };
    gpio_set_intr_type(s.trig_gpio, types[s.params.trig_type]);
    // Clear any stale interrupt status before enabling
    if (s.trig_gpio < 32) {
        gpio_ll_clear_intr_status(&GPIO, 1u << s.trig_gpio);
    } else {
        gpio_ll_clear_intr_status_high(&GPIO, 1u << (s.trig_gpio - 32));
    }
    portENTER_CRITICAL(&s_lock);
    s.arm_total = s.total;
    if (s.state == CAP_STATE_PRETRIG) {
        s.state = CAP_STATE_ARMED;
    }
    portEXIT_CRITICAL(&s_lock);
    gpio_intr_enable(s.trig_gpio);
    ESP_LOGI(TAG, "Trigger armed at sample %" PRIu64, s.arm_total);
}

// Stop the hardware and convert the ring into a linear capture
static void finish(bool keep) {
    set_state(CAP_STATE_STOPPING);
    portENTER_CRITICAL(&s_lock);
    if (!s.stopped) {
        parlio_ll_rx_start_soft_recv(&PARL_IO, false);
        s.stopped = true;
    }
    portEXIT_CRITICAL(&s_lock);
    s.end_us = esp_timer_get_time();
    esp_rom_delay_us(10);  // let the DMA drain the FIFO
    portENTER_CRITICAL(&s_lock);
    if (s.dma_ch >= 0) {
        update_position();  // nodes completed after the last interrupt
    }
    portEXIT_CRITICAL(&s_lock);
    if (PARL_IO.int_raw.rx_fifo_wovf_int_raw) {
        s.overflows++;
        PARL_IO.int_clr.rx_fifo_wovf_int_clr = 1;
    }
    hw_teardown();

    if (!keep) {
        s.result.valid = false;
        set_state(CAP_STATE_IDLE);
        ESP_LOGI(TAG, "Capture aborted");
        return;
    }

    uint64_t total    = s.total;
    uint64_t ring     = s.ring_size;
    // The node after `total` was partially written when the DMA stopped: it overwrote the oldest samples
    uint64_t valid_lo = (total > ring - NODE_SIZE) ? total - (ring - NODE_SIZE) : 0;

    // The driver invalidates the cache per node, but lags behind when interrupts coalesce: the CPU (live view)
    // may still have stale lines of the last nodes cached. Drop the whole ring from the cache.
    esp_cache_msync(s.buf, s.ring_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    uint64_t base_pos = 0;  // stream position at linear index 0 after rotation

    // Make [valid_lo, total) linear in memory
    if (total > ring) {
        uint64_t off = valid_lo % ring;
        uint64_t rot = off & ~7ULL;
        rotate_left(s.buf, ring, rot);
        base_pos = valid_lo - (off - rot);
    }
    const uint8_t* lin = s.buf;

    int64_t  trig  = -1;
    uint64_t start = 0, end = total;
    if (s.triggered) {
        // The coarse position is the node being filled when the GPIO interrupt ran: the edge lies before it by
        // the interrupt latency at most, or within that node
        uint64_t from = (s.trig_coarse > 4 * NODE_SIZE) ? s.trig_coarse - 4 * NODE_SIZE : 0;
        if (from < s.arm_total) from = s.arm_total;
        if (from < valid_lo + 1) from = valid_lo + 1;
        uint64_t to = s.trig_coarse + 2 * NODE_SIZE;
        if (to > total) to = total;
        int64_t  t    = capture_find_trigger(lin, from - base_pos, to - base_pos, s.params.trig_ch, s.params.trig_type);
        uint64_t tpos = (t >= 0) ? (uint64_t)t + base_pos : s.trig_coarse;
        if (t < 0) {
            ESP_LOGW(TAG, "Exact trigger edge not found near %" PRIu64 ", using coarse position", s.trig_coarse);
        }
        start = (tpos > s.pre) ? tpos - s.pre : 0;
        if (start < valid_lo) start = valid_lo;
        end = tpos + s.post;
        if (end > total) end = total;
        trig = (int64_t)(tpos - start);
        ESP_LOGI(TAG, "Trigger at stream %" PRIu64 " (coarse %" PRIu64 ", diff %" PRId64 ")", tpos, s.trig_coarse,
                 (int64_t)tpos - (int64_t)s.trig_coarse);
    } else {
        uint64_t avail = total - valid_lo;
        uint64_t n     = (avail < s.params.depth) ? avail : s.params.depth;
        start          = total - n;
        end            = total;
    }

    s.result.data      = lin + (start - base_pos);
    s.result.n         = (size_t)(end - start);
    s.result.rate_hz   = s.params.rate_hz;
    s.result.trigger   = trig;
    s.result.anomalies = s.anomalies;
    s.result.overflows = s.overflows;
    s.result.valid     = s.result.n > 0;
    s.result.loaded    = false;

    double secs = (s.end_us - s.start_us) / 1e6;
    ESP_LOGI(TAG,
             "Capture done: %u samples (total %" PRIu64 " in %.3f s = %.2f MS/s), trigger %" PRId64
             ", anomalies %" PRIu32 ", overflows %" PRIu32,
             (unsigned)s.result.n, total, secs, secs > 0 ? total / secs / 1e6 : 0, trig, s.anomalies, s.overflows);
    set_state(CAP_STATE_DONE);
}

static void worker_task(void* arg) {
    bool running = false;
    for (;;) {
        uint32_t ev = 0;
        xTaskNotifyWait(0, UINT32_MAX, &ev, running ? pdMS_TO_TICKS(100) : portMAX_DELAY);

        if (ev & EVT_START) {
            esp_err_t res = hw_start();
            if (res != ESP_OK) {
                ESP_LOGE(TAG, "Capture start failed: %s", esp_err_to_name(res));
                s.stopped = true;
                hw_teardown();
                s.error        = res;
                s.result.valid = false;
                set_state(CAP_STATE_ERROR);
                running = false;
                continue;
            }
            running = true;
            if (s.state == CAP_STATE_PRETRIG && s.arm_at == 0) {
                arm_trigger();
            }
        }
        if (!running) {
            continue;
        }
        if (ev & EVT_ABORT) {
            finish(false);
            running = false;
            continue;
        }
        if (ev & EVT_ARM) {
            arm_trigger();
        }
        if (ev & (EVT_DONE | EVT_STOP)) {
            finish(true);
            running = false;
        }
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------------------------------------------

esp_err_t capture_init(void) {
    ESP_RETURN_ON_ERROR(lookup_pins(), TAG, "pin lookup failed");

    s.gdma_awqos = UINT32_MAX;

    size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
    size_t size    = (largest > PSRAM_RESERVE + 1024 * 1024) ? largest - PSRAM_RESERVE : largest / 2;
    if (size > MAX_BUFFER_SIZE) {
        size = MAX_BUFFER_SIZE;
    }
    size  = (size / NODE_SIZE) * NODE_SIZE;
    s.buf = heap_caps_aligned_alloc(BUF_ALIGN, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(s.buf, ESP_ERR_NO_MEM, TAG, "no memory for capture buffer (%u bytes)", (unsigned)size);
    s.buf_size = size;

    // The PARLIO driver mounts the DMA nodes using a stack VLA of 16 bytes per node
    size_t     stack = (size / NODE_SIZE + 8) * MOUNT_CFG_SIZE + 16 * 1024;
    BaseType_t ok    = xTaskCreatePinnedToCoreWithCaps(worker_task, "capture", stack, NULL, configMAX_PRIORITIES - 2,
                                                       &s.worker, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "failed to create worker task");

    ESP_LOGI(TAG, "Capture buffer: %u bytes in PSRAM (max depth %" PRIu32 " samples), worker stack %u bytes",
             (unsigned)s.buf_size, capture_max_depth(), (unsigned)stack);
    return ESP_OK;
}

uint32_t capture_max_depth(void) {
    if (s.buf_size < (RING_SLACK_NODES + 2) * NODE_SIZE) {
        return 0;
    }
    return (uint32_t)(s.buf_size - (RING_SLACK_NODES + 1) * NODE_SIZE);
}

esp_err_t capture_start(const capture_params_t* params) {
    ESP_RETURN_ON_FALSE(params, ESP_ERR_INVALID_ARG, TAG, "no params");
    ESP_RETURN_ON_FALSE(s.worker, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    ESP_RETURN_ON_FALSE(!capture_is_running(), ESP_ERR_INVALID_STATE, TAG, "capture already running");
    ESP_RETURN_ON_FALSE(params->depth >= 1024 && params->depth <= capture_max_depth(), ESP_ERR_INVALID_SIZE, TAG,
                        "invalid depth");
    ESP_RETURN_ON_FALSE(
        params->trig_ch < LA_NUM_CHANNELS && params->trig_type < LA_TRIG_COUNT && params->pretrig_percent <= 100,
        ESP_ERR_INVALID_ARG, TAG, "invalid trigger");
    s.params       = *params;
    s.error        = ESP_OK;
    s.result.valid = false;
    s.stopped      = false;
    s.total        = 0;
    set_state(CAP_STATE_STARTING);
    xTaskNotify(s.worker, EVT_START, eSetBits);
    return ESP_OK;
}

void capture_stop(void) {
    if (capture_is_running() && s.worker) {
        xTaskNotify(s.worker, EVT_STOP, eSetBits);
    }
}

void capture_abort(void) {
    if (capture_is_running() && s.worker) {
        xTaskNotify(s.worker, EVT_ABORT, eSetBits);
    }
}

capture_state_t capture_get_state(void) {
    return s.state;
}

bool capture_is_running(void) {
    capture_state_t st = s.state;
    return st == CAP_STATE_STARTING || st == CAP_STATE_PRETRIG || st == CAP_STATE_ARMED || st == CAP_STATE_CAPTURING ||
           st == CAP_STATE_STOPPING;
}

void capture_get_status(capture_status_t* st) {
    portENTER_CRITICAL(&s_lock);
    if (s.dma_ch >= 0 && !s.stopped && s.unit) {
        update_position();
    }
    st->state     = s.state;
    st->total     = s.total;
    st->anomalies = s.anomalies;
    st->overflows = s.overflows;
    if (s.state == CAP_STATE_PRETRIG) {
        st->needed = s.arm_at;
    } else if (s.stop_target) {
        st->needed = s.stop_target;
    } else {
        st->needed = 0;
    }
    portEXIT_CRITICAL(&s_lock);
    st->ring_size  = s.ring_size;
    st->ring       = s.buf;
    st->rate_hz    = s.params.rate_hz;
    st->error      = s.error;
    st->levels     = capture_read_levels();
    st->elapsed_us = capture_is_running() ? esp_timer_get_time() - s.start_us : s.end_us - s.start_us;
}

const capture_result_t* capture_get_result(void) {
    return &s.result;
}

uint8_t* capture_get_load_buffer(size_t* capacity) {
    s.result.valid  = false;
    s.result.loaded = true;
    if (capacity) {
        *capacity = s.buf_size;
    }
    return s.buf;
}

void capture_set_loaded(size_t n, uint32_t rate_hz, int64_t trigger) {
    s.result.data      = s.buf;
    s.result.n         = n;
    s.result.rate_hz   = rate_hz;
    s.result.trigger   = trigger;
    s.result.anomalies = 0;
    s.result.overflows = 0;
    s.result.valid     = n > 0;
    s.result.loaded    = true;
    set_state(CAP_STATE_DONE);
}
