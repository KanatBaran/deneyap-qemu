/*
 * ESP32-S3 RMT (Remote Control Transceiver) emulation with WS2812 RGB decoder
 *
 * Copyright (c) 2026 deneyap-sim contributors
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/misc/esp32s3_rmt.h"

/* ESP32-S3 RMT register offsets (DR_REG_RMT_BASE = 0x60016000) */
#define RMT_CH0DATA_REG         0x0000
#define RMT_CH0CONF0_REG        0x0020
#define RMT_CH4CONF0_REG        0x0030
#define RMT_CH0STATUS_REG       0x0050
#define RMT_INT_RAW_REG         0x0070
#define RMT_INT_ST_REG          0x0074
#define RMT_INT_ENA_REG         0x0078
#define RMT_INT_CLR_REG         0x007C
#define RMT_CH0_TX_LIM_REG      0x00A0
#define RMT_SYS_CONF_REG        0x00C0
#define RMT_TX_SIM_REG          0x00C4
#define RMT_REF_CNT_RST_REG     0x00C8
#define RMT_DATE_REG            0x00CC
#define RMT_RAM_OFFSET          0x0800
#define RMT_RAM_SIZE            (ESP32S3_RMT_RAM_WORDS * 4)

/* RMT_CHnCONF0_REG bits */
#define RMT_TX_START_BIT        (1u << 0)
#define RMT_MEM_RD_RST_BIT      (1u << 1)
#define RMT_APB_MEM_RST_BIT     (1u << 2)
#define RMT_MEM_SIZE_SHIFT      16
#define RMT_MEM_SIZE_MASK       0xFu

/* ESP32-S3 GPIO Matrix signal index for RMT TX channel 0..3 */
#define ESP32S3_RMT_SIG_OUT0_IDX 81

static void esp32s3_rmt_update_irq(ESP32S3RMTState *s)
{
    qemu_set_irq(s->irq, (s->int_raw & s->int_ena) ? 1 : 0);
}

static void esp32s3_rmt_send_line(ESP32S3RMTState *s, const char *line)
{
    if (!qemu_chr_fe_backend_open(&s->chr)) {
        return;
    }
    qemu_chr_fe_write_all(&s->chr, (const uint8_t *)line, strlen(line));
}

static void esp32s3_rmt_send_rgb(ESP32S3RMTState *s, int ch)
{
    char buf[64];
    snprintf(buf, sizeof(buf), "RGB %d %d %u %u %u\n",
             ch, s->last_pin[ch],
             (unsigned)s->last_r[ch],
             (unsigned)s->last_g[ch],
             (unsigned)s->last_b[ch]);
    esp32s3_rmt_send_line(s, buf);
}

static int esp32s3_rmt_find_pin(const ESP32S3RMTState *s, int ch)
{
    if (!s->gpio) {
        return -1;
    }
    uint32_t sig = ESP32S3_RMT_SIG_OUT0_IDX + (uint32_t)ch;
    for (int p = 0; p < ESP32S3_GPIO_COUNT; p++) {
        if ((s->gpio->func_out_sel[p] & 0x1FFu) == sig) {
            return p;
        }
    }
    return -1;
}

static void esp32s3_rmt_decode_ws2812(ESP32S3RMTState *s, int ch)
{
    uint32_t mem_blocks = (s->ch_conf0[ch] >> RMT_MEM_SIZE_SHIFT) & RMT_MEM_SIZE_MASK;
    if (mem_blocks == 0) {
        mem_blocks = 1;
    }
    uint32_t base = (uint32_t)ch * ESP32S3_RMT_BLOCK_WORDS;
    uint32_t max_words = mem_blocks * ESP32S3_RMT_BLOCK_WORDS;
    if (base + max_words > ESP32S3_RMT_RAM_WORDS) {
        max_words = ESP32S3_RMT_RAM_WORDS - base;
    }

    uint8_t bytes[3] = {0, 0, 0};
    int bit_idx = 0;

    for (uint32_t i = 0; i < max_words && bit_idx < 24; i++) {
        uint32_t sym = s->ram[base + i];
        uint32_t dur0 = sym & 0x7FFFu;
        uint32_t lvl0 = (sym >> 15) & 1u;
        uint32_t dur1 = (sym >> 16) & 0x7FFFu;
        uint32_t lvl1 = (sym >> 31) & 1u;

        /* Zero duration marks end of RMT transmission */
        if (dur0 == 0) {
            break;
        }

        /* WS2812 bit: high pulse (lvl0=1) followed by low pulse (lvl1=0).
         * T1H > T1L -> bit 1, T0H < T0L -> bit 0 (clock-divider independent). */
        if (lvl0 == 1 && lvl1 == 0 && dur1 > 0) {
            int bit = (dur0 > dur1) ? 1 : 0;
            bytes[bit_idx / 8] = (uint8_t)((bytes[bit_idx / 8] << 1) | bit);
            bit_idx++;
        }
    }

    if (bit_idx == 24) {
        /* WS2812B wire order is GRB */
        s->last_g[ch] = bytes[0];
        s->last_r[ch] = bytes[1];
        s->last_b[ch] = bytes[2];
        s->last_pin[ch] = esp32s3_rmt_find_pin(s, ch);
        s->has_rgb[ch] = true;
        esp32s3_rmt_send_rgb(s, ch);
    }
}

static void esp32s3_rmt_tx_done(ESP32S3RMTState *s, int ch)
{
    esp32s3_rmt_decode_ws2812(s, ch);
    s->ch_conf0[ch] &= ~RMT_TX_START_BIT;
    s->int_raw |= (1u << ch); /* CHn_TX_END_INT_RAW */
    esp32s3_rmt_update_irq(s);
}

static void esp32s3_rmt_tx_timer_0(void *opaque) { esp32s3_rmt_tx_done(ESP32S3_RMT(opaque), 0); }
static void esp32s3_rmt_tx_timer_1(void *opaque) { esp32s3_rmt_tx_done(ESP32S3_RMT(opaque), 1); }
static void esp32s3_rmt_tx_timer_2(void *opaque) { esp32s3_rmt_tx_done(ESP32S3_RMT(opaque), 2); }
static void esp32s3_rmt_tx_timer_3(void *opaque) { esp32s3_rmt_tx_done(ESP32S3_RMT(opaque), 3); }

static uint64_t esp32s3_rmt_read(void *opaque, hwaddr addr, unsigned int size)
{
    ESP32S3RMTState *s = ESP32S3_RMT(opaque);

    if (addr >= RMT_RAM_OFFSET && addr < RMT_RAM_OFFSET + RMT_RAM_SIZE) {
        return s->ram[(addr - RMT_RAM_OFFSET) / 4];
    }

    if (addr >= RMT_CH0CONF0_REG && addr < RMT_CH0CONF0_REG + ESP32S3_RMT_TX_CHANNELS * 4) {
        return s->ch_conf0[(addr - RMT_CH0CONF0_REG) / 4];
    }
    if (addr >= RMT_CH4CONF0_REG && addr < RMT_CH4CONF0_REG + 8 * 4) {
        return s->rx_conf[(addr - RMT_CH4CONF0_REG) / 4];
    }
    if (addr >= RMT_CH0STATUS_REG && addr < RMT_CH0STATUS_REG + ESP32S3_RMT_TOTAL_CHANNELS * 4) {
        return 0; /* Idle state */
    }
    if (addr >= RMT_CH0_TX_LIM_REG && addr < RMT_CH0_TX_LIM_REG + ESP32S3_RMT_TX_CHANNELS * 4) {
        return s->ch_tx_lim[(addr - RMT_CH0_TX_LIM_REG) / 4];
    }

    switch (addr) {
    case RMT_INT_RAW_REG:
        return s->int_raw;
    case RMT_INT_ST_REG:
        return s->int_raw & s->int_ena;
    case RMT_INT_ENA_REG:
        return s->int_ena;
    case RMT_SYS_CONF_REG:
        return s->sys_conf;
    case RMT_TX_SIM_REG:
        return s->tx_sim;
    case RMT_DATE_REG:
        return 0x21020201u;
    default:
        return 0;
    }
}

static void esp32s3_rmt_write(void *opaque, hwaddr addr,
                              uint64_t value, unsigned int size)
{
    ESP32S3RMTState *s = ESP32S3_RMT(opaque);
    uint32_t v32 = (uint32_t)value;

    if (addr >= RMT_RAM_OFFSET && addr < RMT_RAM_OFFSET + RMT_RAM_SIZE) {
        s->ram[(addr - RMT_RAM_OFFSET) / 4] = v32;
        return;
    }

    /* FIFO mode writes (RMT_CHnDATA_REG, ch 0..3) */
    if (addr < ESP32S3_RMT_TX_CHANNELS * 4) {
        int ch = (int)(addr / 4);
        uint32_t idx = s->fifo_wr_idx[ch] % ESP32S3_RMT_BLOCK_WORDS;
        s->ram[ch * ESP32S3_RMT_BLOCK_WORDS + idx] = v32;
        s->fifo_wr_idx[ch] = idx + 1;
        return;
    }

    if (addr >= RMT_CH0CONF0_REG && addr < RMT_CH0CONF0_REG + ESP32S3_RMT_TX_CHANNELS * 4) {
        int ch = (int)((addr - RMT_CH0CONF0_REG) / 4);
        if (v32 & (RMT_MEM_RD_RST_BIT | RMT_APB_MEM_RST_BIT)) {
            s->fifo_wr_idx[ch] = 0;
        }
        s->ch_conf0[ch] = v32 & ~(RMT_MEM_RD_RST_BIT | RMT_APB_MEM_RST_BIT);
        if (v32 & RMT_TX_START_BIT) {
            /* Complete TX asynchronously after ~50 us virtual time */
            timer_mod(&s->tx_timer[ch],
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        }
        return;
    }

    if (addr >= RMT_CH4CONF0_REG && addr < RMT_CH4CONF0_REG + 8 * 4) {
        s->rx_conf[(addr - RMT_CH4CONF0_REG) / 4] = v32;
        return;
    }

    if (addr >= RMT_CH0_TX_LIM_REG && addr < RMT_CH0_TX_LIM_REG + ESP32S3_RMT_TX_CHANNELS * 4) {
        s->ch_tx_lim[(addr - RMT_CH0_TX_LIM_REG) / 4] = v32;
        return;
    }

    switch (addr) {
    case RMT_INT_ENA_REG:
        s->int_ena = v32;
        esp32s3_rmt_update_irq(s);
        break;
    case RMT_INT_CLR_REG:
        s->int_raw &= ~v32;
        esp32s3_rmt_update_irq(s);
        break;
    case RMT_SYS_CONF_REG:
        s->sys_conf = v32;
        break;
    case RMT_TX_SIM_REG:
        s->tx_sim = v32;
        break;
    default:
        break;
    }
}

static const MemoryRegionOps esp32s3_rmt_ops = {
    .read = esp32s3_rmt_read,
    .write = esp32s3_rmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ----- External chardev protocol ----- */

static int esp32s3_rmt_chr_can_receive(void *opaque)
{
    return 64;
}

static void esp32s3_rmt_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    ESP32S3RMTState *s = ESP32S3_RMT(opaque);

    for (int i = 0; i < size; i++) {
        char c = (char)buf[i];
        if (c == '\n' || c == '\r') {
            if (s->rx_len > 0) {
                s->rx_buf[s->rx_len] = '\0';
                if (strcmp(s->rx_buf, "DUMP") == 0) {
                    for (int ch = 0; ch < ESP32S3_RMT_TX_CHANNELS; ch++) {
                        if (s->has_rgb[ch]) {
                            esp32s3_rmt_send_rgb(s, ch);
                        }
                    }
                }
                s->rx_len = 0;
            }
        } else if (s->rx_len + 1 < sizeof(s->rx_buf)) {
            s->rx_buf[s->rx_len++] = c;
        }
    }
}

static void esp32s3_rmt_chr_event(void *opaque, QEMUChrEvent event)
{
    ESP32S3RMTState *s = ESP32S3_RMT(opaque);

    if (event == CHR_EVENT_OPENED) {
        s->rx_len = 0;
        for (int ch = 0; ch < ESP32S3_RMT_TX_CHANNELS; ch++) {
            if (s->has_rgb[ch]) {
                esp32s3_rmt_send_rgb(s, ch);
            }
        }
    }
}

/* ----- Device lifecycle ----- */

static void esp32s3_rmt_reset_hold(Object *obj, ResetType type)
{
    ESP32S3RMTState *s = ESP32S3_RMT(obj);

    for (int ch = 0; ch < ESP32S3_RMT_TX_CHANNELS; ch++) {
        timer_del(&s->tx_timer[ch]);
        s->ch_conf0[ch] = (1u << RMT_MEM_SIZE_SHIFT);
        s->ch_tx_lim[ch] = 0x80;
        s->fifo_wr_idx[ch] = 0;
        s->last_r[ch] = 0;
        s->last_g[ch] = 0;
        s->last_b[ch] = 0;
        s->last_pin[ch] = -1;
        s->has_rgb[ch] = false;
    }
    memset(s->rx_conf, 0, sizeof(s->rx_conf));
    memset(s->ram, 0, sizeof(s->ram));
    s->int_raw = 0;
    s->int_ena = 0;
    s->sys_conf = 0x80000001u;
    s->tx_sim = 0;
    qemu_irq_lower(s->irq);
}

static void esp32s3_rmt_realize(DeviceState *dev, Error **errp)
{
    ESP32S3RMTState *s = ESP32S3_RMT(dev);

    qemu_chr_fe_set_handlers(&s->chr, esp32s3_rmt_chr_can_receive,
                             esp32s3_rmt_chr_receive, esp32s3_rmt_chr_event,
                             NULL, s, NULL, true);
}

static void esp32s3_rmt_init(Object *obj)
{
    ESP32S3RMTState *s = ESP32S3_RMT(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &esp32s3_rmt_ops, s,
                          TYPE_ESP32S3_RMT, 0x1000);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);

    timer_init_ns(&s->tx_timer[0], QEMU_CLOCK_VIRTUAL, esp32s3_rmt_tx_timer_0, s);
    timer_init_ns(&s->tx_timer[1], QEMU_CLOCK_VIRTUAL, esp32s3_rmt_tx_timer_1, s);
    timer_init_ns(&s->tx_timer[2], QEMU_CLOCK_VIRTUAL, esp32s3_rmt_tx_timer_2, s);
    timer_init_ns(&s->tx_timer[3], QEMU_CLOCK_VIRTUAL, esp32s3_rmt_tx_timer_3, s);
}

static Property esp32s3_rmt_properties[] = {
    DEFINE_PROP_CHR("chardev", ESP32S3RMTState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32s3_rmt_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = esp32s3_rmt_reset_hold;
    dc->realize = esp32s3_rmt_realize;
    device_class_set_props(dc, esp32s3_rmt_properties);
}

static const TypeInfo esp32s3_rmt_info = {
    .name = TYPE_ESP32S3_RMT,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(ESP32S3RMTState),
    .instance_init = esp32s3_rmt_init,
    .class_init = esp32s3_rmt_class_init,
};

static void esp32s3_rmt_register_types(void)
{
    type_register_static(&esp32s3_rmt_info);
}

type_init(esp32s3_rmt_register_types)
