/*
 * ESP32-S3 GPIO & IO_MUX emulation with optional chardev bridge
 *
 * Copyright (c) 2023 Espressif Systems (Shanghai) Co. Ltd.
 * Copyright (c) 2026 deneyap-sim contributors
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "hw/registerfields.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/gpio/esp32s3_gpio.h"

/* ESP32-S3 GPIO register offsets (DR_REG_GPIO_BASE = 0x60004000) */
#define ESP32S3_GPIO_OUT_REG            0x0004
#define ESP32S3_GPIO_OUT_W1TS_REG       0x0008
#define ESP32S3_GPIO_OUT_W1TC_REG       0x000C
#define ESP32S3_GPIO_OUT1_REG           0x0010
#define ESP32S3_GPIO_OUT1_W1TS_REG      0x0014
#define ESP32S3_GPIO_OUT1_W1TC_REG      0x0018
#define ESP32S3_GPIO_ENABLE_REG         0x0020
#define ESP32S3_GPIO_ENABLE_W1TS_REG    0x0024
#define ESP32S3_GPIO_ENABLE_W1TC_REG    0x0028
#define ESP32S3_GPIO_ENABLE1_REG        0x002C
#define ESP32S3_GPIO_ENABLE1_W1TS_REG   0x0030
#define ESP32S3_GPIO_ENABLE1_W1TC_REG   0x0034
#define ESP32S3_GPIO_STRAP_REG          0x0038
#define ESP32S3_GPIO_IN_REG             0x003C
#define ESP32S3_GPIO_IN1_REG            0x0040
#define ESP32S3_GPIO_STATUS_REG         0x0044
#define ESP32S3_GPIO_STATUS_W1TS_REG    0x0048
#define ESP32S3_GPIO_STATUS_W1TC_REG    0x004C
#define ESP32S3_GPIO_STATUS1_REG        0x0050
#define ESP32S3_GPIO_STATUS1_W1TS_REG   0x0054
#define ESP32S3_GPIO_STATUS1_W1TC_REG   0x0058
#define ESP32S3_GPIO_PCPU_INT_REG       0x005C
#define ESP32S3_GPIO_PCPU_INT1_REG      0x0068
#define ESP32S3_GPIO_PIN0_REG           0x0074
#define ESP32S3_GPIO_FUNC0_IN_SEL_REG   0x0154
#define ESP32S3_GPIO_FUNC0_OUT_SEL_REG  0x0554

#define ESP32S3_GPIO_HI_MASK            ((1ULL << (ESP32S3_GPIO_COUNT - 32)) - 1ULL)

static uint64_t esp32s3_gpio_effective_in(const ESP32S3GPIOState *s)
{
    uint64_t ext_eff = (s->ext_level & s->ext_drive) |
                       (s->pullup & ~s->ext_drive);
    return ((s->out & s->enable) | (ext_eff & ~s->enable)) & ESP32S3_GPIO_MASK;
}

static void esp32s3_gpio_send_line(ESP32S3GPIOState *s, const char *line)
{
    if (!qemu_chr_fe_backend_open(&s->chr)) {
        return;
    }
    qemu_chr_fe_write_all(&s->chr, (const uint8_t *)line, strlen(line));
}

static void esp32s3_gpio_send_state(ESP32S3GPIOState *s)
{
    char buf[96];
    uint64_t in_val = esp32s3_gpio_effective_in(s);
    snprintf(buf, sizeof(buf), "STATE %" PRIx64 " %" PRIx64 " %" PRIx64 "\n",
             s->out & ESP32S3_GPIO_MASK,
             s->enable & ESP32S3_GPIO_MASK,
             in_val);
    esp32s3_gpio_send_line(s, buf);
}

static void esp32s3_gpio_notify_changes(ESP32S3GPIOState *s,
                                        uint64_t prev_out,
                                        uint64_t prev_enable)
{
    if (!qemu_chr_fe_backend_open(&s->chr)) {
        return;
    }
    uint64_t changed = ((s->out ^ prev_out) | (s->enable ^ prev_enable)) &
                       ESP32S3_GPIO_MASK;
    if (!changed) {
        return;
    }
    uint64_t eff_in = esp32s3_gpio_effective_in(s);
    char buf[48];
    for (int p = 0; p < ESP32S3_GPIO_COUNT; p++) {
        uint64_t bit = 1ULL << p;
        if (changed & bit) {
            int val = (eff_in & bit) ? 1 : 0;
            const char *dir = (s->enable & bit) ? "OUT" : "IN";
            snprintf(buf, sizeof(buf), "GPIO %d %d %s\n", p, val, dir);
            esp32s3_gpio_send_line(s, buf);
        }
    }
}

static void esp32s3_gpio_update_irq(ESP32S3GPIOState *s)
{
    bool active = false;
    for (int p = 0; p < ESP32S3_GPIO_COUNT; p++) {
        if ((s->int_status & (1ULL << p)) && ((s->pin_cfg[p] >> 13) & 0x1F)) {
            active = true;
            break;
        }
    }
    qemu_set_irq(s->parent.irq, active ? 1 : 0);
}

static void esp32s3_gpio_update_in(ESP32S3GPIOState *s)
{
    uint64_t new_in = esp32s3_gpio_effective_in(s);
    uint64_t prev_in = s->last_in;
    s->last_in = new_in;

    uint64_t rising = new_in & ~prev_in;
    uint64_t falling = ~new_in & prev_in;

    for (int p = 0; p < ESP32S3_GPIO_COUNT; p++) {
        uint32_t cfg = s->pin_cfg[p];
        uint32_t int_type = (cfg >> 7) & 0x7;
        uint32_t int_ena = (cfg >> 13) & 0x1F;
        if (!int_type || !int_ena) {
            continue;
        }
        uint64_t bit = 1ULL << p;
        bool trig = false;
        switch (int_type) {
        case 1: /* posedge */
            trig = (rising & bit) != 0;
            break;
        case 2: /* negedge */
            trig = (falling & bit) != 0;
            break;
        case 3: /* anyedge */
            trig = ((rising | falling) & bit) != 0;
            break;
        case 4: /* low level */
            trig = (new_in & bit) == 0;
            break;
        case 5: /* high level */
            trig = (new_in & bit) != 0;
            break;
        default:
            break;
        }
        if (trig) {
            s->int_status |= bit;
        }
    }
    esp32s3_gpio_update_irq(s);
}

static uint64_t esp32s3_gpio_pcpu_int(const ESP32S3GPIOState *s)
{
    uint64_t mask = 0;
    for (int p = 0; p < ESP32S3_GPIO_COUNT; p++) {
        if ((s->int_status & (1ULL << p)) && ((s->pin_cfg[p] >> 13) & 0x1F)) {
            mask |= (1ULL << p);
        }
    }
    return mask;
}

static uint64_t esp32s3_gpio_read(void *opaque, hwaddr addr, unsigned int size)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(opaque);

    switch (addr) {
    case ESP32S3_GPIO_OUT_REG:
        return (uint32_t)(s->out & 0xFFFFFFFFULL);
    case ESP32S3_GPIO_OUT1_REG:
        return (uint32_t)((s->out >> 32) & ESP32S3_GPIO_HI_MASK);
    case ESP32S3_GPIO_ENABLE_REG:
        return (uint32_t)(s->enable & 0xFFFFFFFFULL);
    case ESP32S3_GPIO_ENABLE1_REG:
        return (uint32_t)((s->enable >> 32) & ESP32S3_GPIO_HI_MASK);
    case ESP32S3_GPIO_STRAP_REG:
        return s->parent.strap_mode;
    case ESP32S3_GPIO_IN_REG:
        return (uint32_t)(esp32s3_gpio_effective_in(s) & 0xFFFFFFFFULL);
    case ESP32S3_GPIO_IN1_REG:
        return (uint32_t)((esp32s3_gpio_effective_in(s) >> 32) & ESP32S3_GPIO_HI_MASK);
    case ESP32S3_GPIO_STATUS_REG:
        return (uint32_t)(s->int_status & 0xFFFFFFFFULL);
    case ESP32S3_GPIO_STATUS1_REG:
        return (uint32_t)((s->int_status >> 32) & ESP32S3_GPIO_HI_MASK);
    case ESP32S3_GPIO_PCPU_INT_REG:
        return (uint32_t)(esp32s3_gpio_pcpu_int(s) & 0xFFFFFFFFULL);
    case ESP32S3_GPIO_PCPU_INT1_REG:
        return (uint32_t)((esp32s3_gpio_pcpu_int(s) >> 32) & ESP32S3_GPIO_HI_MASK);
    default:
        break;
    }

    if (addr >= ESP32S3_GPIO_PIN0_REG &&
        addr < ESP32S3_GPIO_PIN0_REG + ESP32S3_GPIO_COUNT * 4) {
        return s->pin_cfg[(addr - ESP32S3_GPIO_PIN0_REG) / 4];
    }
    if (addr >= ESP32S3_GPIO_FUNC0_IN_SEL_REG &&
        addr < ESP32S3_GPIO_FUNC0_IN_SEL_REG + ESP32S3_FUNC_IN_COUNT * 4) {
        return s->func_in_sel[(addr - ESP32S3_GPIO_FUNC0_IN_SEL_REG) / 4];
    }
    if (addr >= ESP32S3_GPIO_FUNC0_OUT_SEL_REG &&
        addr < ESP32S3_GPIO_FUNC0_OUT_SEL_REG + ESP32S3_GPIO_COUNT * 4) {
        return s->func_out_sel[(addr - ESP32S3_GPIO_FUNC0_OUT_SEL_REG) / 4];
    }

    return 0;
}

static void esp32s3_gpio_write(void *opaque, hwaddr addr,
                               uint64_t value, unsigned int size)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(opaque);
    uint64_t prev_out = s->out;
    uint64_t prev_enable = s->enable;
    uint32_t v32 = (uint32_t)value;
    uint64_t vhi = ((uint64_t)v32 & ESP32S3_GPIO_HI_MASK) << 32;

    switch (addr) {
    case ESP32S3_GPIO_OUT_REG:
        s->out = (s->out & ~0xFFFFFFFFULL) | (uint64_t)v32;
        break;
    case ESP32S3_GPIO_OUT_W1TS_REG:
        s->out |= (uint64_t)v32;
        break;
    case ESP32S3_GPIO_OUT_W1TC_REG:
        s->out &= ~(uint64_t)v32;
        break;
    case ESP32S3_GPIO_OUT1_REG:
        s->out = (s->out & 0xFFFFFFFFULL) | vhi;
        break;
    case ESP32S3_GPIO_OUT1_W1TS_REG:
        s->out |= vhi;
        break;
    case ESP32S3_GPIO_OUT1_W1TC_REG:
        s->out &= ~vhi;
        break;
    case ESP32S3_GPIO_ENABLE_REG:
        s->enable = (s->enable & ~0xFFFFFFFFULL) | (uint64_t)v32;
        break;
    case ESP32S3_GPIO_ENABLE_W1TS_REG:
        s->enable |= (uint64_t)v32;
        break;
    case ESP32S3_GPIO_ENABLE_W1TC_REG:
        s->enable &= ~(uint64_t)v32;
        break;
    case ESP32S3_GPIO_ENABLE1_REG:
        s->enable = (s->enable & 0xFFFFFFFFULL) | vhi;
        break;
    case ESP32S3_GPIO_ENABLE1_W1TS_REG:
        s->enable |= vhi;
        break;
    case ESP32S3_GPIO_ENABLE1_W1TC_REG:
        s->enable &= ~vhi;
        break;
    case ESP32S3_GPIO_STATUS_REG:
        s->int_status = (s->int_status & ~0xFFFFFFFFULL) | (uint64_t)v32;
        esp32s3_gpio_update_irq(s);
        return;
    case ESP32S3_GPIO_STATUS_W1TS_REG:
        s->int_status |= (uint64_t)v32;
        esp32s3_gpio_update_irq(s);
        return;
    case ESP32S3_GPIO_STATUS_W1TC_REG:
        s->int_status &= ~(uint64_t)v32;
        esp32s3_gpio_update_irq(s);
        return;
    case ESP32S3_GPIO_STATUS1_REG:
        s->int_status = (s->int_status & 0xFFFFFFFFULL) | vhi;
        esp32s3_gpio_update_irq(s);
        return;
    case ESP32S3_GPIO_STATUS1_W1TS_REG:
        s->int_status |= vhi;
        esp32s3_gpio_update_irq(s);
        return;
    case ESP32S3_GPIO_STATUS1_W1TC_REG:
        s->int_status &= ~vhi;
        esp32s3_gpio_update_irq(s);
        return;
    default:
        if (addr >= ESP32S3_GPIO_PIN0_REG &&
            addr < ESP32S3_GPIO_PIN0_REG + ESP32S3_GPIO_COUNT * 4) {
            s->pin_cfg[(addr - ESP32S3_GPIO_PIN0_REG) / 4] = v32;
            esp32s3_gpio_update_in(s);
        } else if (addr >= ESP32S3_GPIO_FUNC0_IN_SEL_REG &&
                   addr < ESP32S3_GPIO_FUNC0_IN_SEL_REG + ESP32S3_FUNC_IN_COUNT * 4) {
            s->func_in_sel[(addr - ESP32S3_GPIO_FUNC0_IN_SEL_REG) / 4] = v32;
        } else if (addr >= ESP32S3_GPIO_FUNC0_OUT_SEL_REG &&
                   addr < ESP32S3_GPIO_FUNC0_OUT_SEL_REG + ESP32S3_GPIO_COUNT * 4) {
            s->func_out_sel[(addr - ESP32S3_GPIO_FUNC0_OUT_SEL_REG) / 4] = v32;
        }
        return;
    }

    s->out &= ESP32S3_GPIO_MASK;
    s->enable &= ESP32S3_GPIO_MASK;
    esp32s3_gpio_update_in(s);
    esp32s3_gpio_notify_changes(s, prev_out, prev_enable);
}

static const MemoryRegionOps esp32s3_gpio_ops = {
    .read = esp32s3_gpio_read,
    .write = esp32s3_gpio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static uint64_t esp32s3_iomux_read(void *opaque, hwaddr addr, unsigned int size)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(opaque);

    if (addr == 0) {
        return s->iomux_pin_ctrl;
    }
    if (addr >= 4 && addr < 4 + ESP32S3_GPIO_COUNT * 4) {
        return s->iomux_regs[(addr - 4) / 4];
    }
    return 0;
}

static void esp32s3_iomux_write(void *opaque, hwaddr addr,
                                uint64_t value, unsigned int size)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(opaque);
    uint32_t v32 = (uint32_t)value;

    if (addr == 0) {
        s->iomux_pin_ctrl = v32;
        return;
    }
    if (addr >= 4 && addr < 4 + ESP32S3_GPIO_COUNT * 4) {
        int pin = (addr - 4) / 4;
        uint64_t bit = 1ULL << pin;
        s->iomux_regs[pin] = v32;
        if (v32 & (1u << ESP_IOMUX_FUN_PU_BIT)) {
            s->pullup |= bit;
        } else {
            s->pullup &= ~bit;
        }
        if (v32 & (1u << ESP_IOMUX_FUN_PD_BIT)) {
            s->pulldown |= bit;
        } else {
            s->pulldown &= ~bit;
        }
        esp32s3_gpio_update_in(s);
    }
}

static const MemoryRegionOps esp32s3_iomux_ops = {
    .read = esp32s3_iomux_read,
    .write = esp32s3_iomux_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/* ----- External chardev protocol ----- */

static void esp32s3_gpio_handle_cmd(ESP32S3GPIOState *s, const char *line)
{
    int pin = -1;
    char val_ch = 0;

    if (strcmp(line, "DUMP") == 0) {
        esp32s3_gpio_send_state(s);
        return;
    }

    if (sscanf(line, "IN %d %c", &pin, &val_ch) == 2 &&
        pin >= 0 && pin < ESP32S3_GPIO_COUNT) {
        uint64_t bit = 1ULL << pin;
        if (val_ch == '0') {
            s->ext_drive |= bit;
            s->ext_level &= ~bit;
        } else if (val_ch == '1') {
            s->ext_drive |= bit;
            s->ext_level |= bit;
        } else if (val_ch == 'Z' || val_ch == 'z') {
            s->ext_drive &= ~bit;
        }
        esp32s3_gpio_update_in(s);
    }
}

static int esp32s3_gpio_chr_can_receive(void *opaque)
{
    return 64;
}

static void esp32s3_gpio_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(opaque);

    for (int i = 0; i < size; i++) {
        char c = (char)buf[i];
        if (c == '\n' || c == '\r') {
            if (s->rx_len > 0) {
                s->rx_buf[s->rx_len] = '\0';
                esp32s3_gpio_handle_cmd(s, s->rx_buf);
                s->rx_len = 0;
            }
        } else if (s->rx_len + 1 < sizeof(s->rx_buf)) {
            s->rx_buf[s->rx_len++] = c;
        }
    }
}

static void esp32s3_gpio_chr_event(void *opaque, QEMUChrEvent event)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(opaque);

    if (event == CHR_EVENT_OPENED) {
        s->rx_len = 0;
        esp32s3_gpio_send_state(s);
    }
}

/* ----- Device lifecycle ----- */

static void esp32s3_gpio_reset_hold(Object *obj, ResetType type)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(obj);

    s->out = 0;
    s->enable = 0;
    s->pullup = 0;
    s->pulldown = 0;
    s->int_status = 0;
    s->iomux_pin_ctrl = 0;
    memset(s->pin_cfg, 0, sizeof(s->pin_cfg));
    memset(s->func_in_sel, 0, sizeof(s->func_in_sel));
    memset(s->func_out_sel, 0, sizeof(s->func_out_sel));
    memset(s->iomux_regs, 0, sizeof(s->iomux_regs));
    s->last_in = esp32s3_gpio_effective_in(s);
    qemu_irq_lower(s->parent.irq);
}

static void esp32s3_gpio_realize(DeviceState *dev, Error **errp)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(dev);

    qemu_chr_fe_set_handlers(&s->chr, esp32s3_gpio_chr_can_receive,
                             esp32s3_gpio_chr_receive, esp32s3_gpio_chr_event,
                             NULL, s, NULL, true);
}

static void esp32s3_gpio_init(Object *obj)
{
    ESP32S3GPIOState *s = ESP32S3_GPIO(obj);

    /* Set the default value for the strap_mode property */
    object_property_set_int(obj, "strap_mode", ESP32S3_STRAP_MODE_FLASH_BOOT, &error_fatal);

    /* Override parent 32-bit ops with full 49-pin ESP32-S3 GPIO & IO_MUX ops */
    s->parent.iomem.ops = &esp32s3_gpio_ops;
    s->parent.iomem.opaque = s;
    s->parent.iomux.ops = &esp32s3_iomux_ops;
    s->parent.iomux.opaque = s;
}

static Property esp32s3_gpio_properties[] = {
    DEFINE_PROP_CHR("chardev", ESP32S3GPIOState, chr),
    DEFINE_PROP_END_OF_LIST(),
};

static void esp32s3_gpio_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    rc->phases.hold = esp32s3_gpio_reset_hold;
    dc->realize = esp32s3_gpio_realize;
    device_class_set_props(dc, esp32s3_gpio_properties);
}

static const TypeInfo esp32s3_gpio_info = {
    .name = TYPE_ESP32S3_GPIO,
    .parent = TYPE_ESP32_GPIO,
    .instance_size = sizeof(ESP32S3GPIOState),
    .instance_init = esp32s3_gpio_init,
    .class_init = esp32s3_gpio_class_init,
    .class_size = sizeof(ESP32S3GPIOClass),
};

static void esp32s3_gpio_register_types(void)
{
    type_register_static(&esp32s3_gpio_info);
}

type_init(esp32s3_gpio_register_types)
