#pragma once

#include "hw/sysbus.h"
#include "hw/hw.h"
#include "chardev/char-fe.h"
#include "qemu/timer.h"
#include "hw/gpio/esp32s3_gpio.h"

#define TYPE_ESP32S3_RMT "esp32s3.rmt"
#define ESP32S3_RMT(obj) OBJECT_CHECK(ESP32S3RMTState, (obj), TYPE_ESP32S3_RMT)

#define ESP32S3_RMT_TX_CHANNELS     4
#define ESP32S3_RMT_TOTAL_CHANNELS  8
#define ESP32S3_RMT_BLOCK_WORDS     48
#define ESP32S3_RMT_RAM_WORDS       (ESP32S3_RMT_TOTAL_CHANNELS * ESP32S3_RMT_BLOCK_WORDS)

typedef struct ESP32S3RMTState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;

    /* Optional link to GPIO controller for resolving RMT_SIG_OUTn -> GPIO pin */
    ESP32S3GPIOState *gpio;

    /* Optional chardev socket for external RGB / RMT bridge */
    CharBackend chr;
    char rx_buf[64];
    size_t rx_len;

    /* Registers */
    uint32_t ch_conf0[ESP32S3_RMT_TX_CHANNELS];
    uint32_t ch_tx_lim[ESP32S3_RMT_TX_CHANNELS];
    uint32_t rx_conf[8];        /* RX channels 4..7 conf0/conf1 (0x0030..0x004C) */
    uint32_t int_raw;
    uint32_t int_ena;
    uint32_t sys_conf;
    uint32_t tx_sim;

    /* RMT RAM: 8 channels x 48 32-bit symbols (0x0800..0x0DFF) */
    uint32_t ram[ESP32S3_RMT_RAM_WORDS];
    uint32_t fifo_wr_idx[ESP32S3_RMT_TX_CHANNELS];

    /* Async TX completion timers */
    QEMUTimer tx_timer[ESP32S3_RMT_TX_CHANNELS];

    /* Last decoded WS2812 RGB color per TX channel */
    uint8_t last_r[ESP32S3_RMT_TX_CHANNELS];
    uint8_t last_g[ESP32S3_RMT_TX_CHANNELS];
    uint8_t last_b[ESP32S3_RMT_TX_CHANNELS];
    int last_pin[ESP32S3_RMT_TX_CHANNELS];
    bool has_rgb[ESP32S3_RMT_TX_CHANNELS];
} ESP32S3RMTState;
