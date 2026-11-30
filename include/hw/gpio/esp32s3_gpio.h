#pragma once

#include "hw/sysbus.h"
#include "hw/hw.h"
#include "hw/registerfields.h"
#include "chardev/char-fe.h"
#include "esp32_gpio.h"

#define TYPE_ESP32S3_GPIO "esp32s3.gpio"
#define ESP32S3_GPIO(obj)           OBJECT_CHECK(ESP32S3GPIOState, (obj), TYPE_ESP32S3_GPIO)
#define ESP32S3_GPIO_GET_CLASS(obj) OBJECT_GET_CLASS(ESP32S3GPIOClass, obj, TYPE_ESP32S3_GPIO)
#define ESP32S3_GPIO_CLASS(klass)   OBJECT_CLASS_CHECK(ESP32S3GPIOClass, klass, TYPE_ESP32S3_GPIO)

/* Bootstrap options for ESP32-S3 (4-bit) */
#define ESP32S3_STRAP_MODE_FLASH_BOOT 0x4   /* SPI Boot */

#define ESP32S3_GPIO_COUNT      49
#define ESP32S3_GPIO_MASK       ((UINT64_C(1) << ESP32S3_GPIO_COUNT) - 1)
#define ESP32S3_FUNC_IN_COUNT   256

typedef struct ESP32S3State {
    Esp32GpioState parent;

    /* Optional chardev socket for external simulator bridge */
    CharBackend chr;
    char rx_buf[128];
    size_t rx_len;

    /* 49-pin (GPIO 0..48) state bitmasks */
    uint64_t out;
    uint64_t enable;
    uint64_t pullup;
    uint64_t pulldown;
    uint64_t ext_drive;     /* bit=1: pin driven externally by simulator */
    uint64_t ext_level;     /* external drive level when ext_drive bit=1 */
    uint64_t last_in;       /* previous effective input for edge detection */
    uint64_t int_status;

    /* Per-pin & matrix configuration registers */
    uint32_t pin_cfg[ESP32S3_GPIO_COUNT];
    uint32_t func_in_sel[ESP32S3_FUNC_IN_COUNT];
    uint32_t func_out_sel[ESP32S3_GPIO_COUNT];

    /* IO_MUX registers (0x0000 = PIN_CTRL, 0x0004 + 4*n = GPIO n) */
    uint32_t iomux_pin_ctrl;
    uint32_t iomux_regs[ESP32S3_GPIO_COUNT];
} ESP32S3GPIOState;

typedef struct ESP32S3GPIOClass {
    Esp32GpioClass parent;
} ESP32S3GPIOClass;
