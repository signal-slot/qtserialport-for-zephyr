// Copyright (C) 2026 The Qt Company Ltd.
// SPDX-License-Identifier: LicenseRef-Qt-Commercial OR LGPL-3.0-only OR GPL-2.0-only OR GPL-3.0-only

#include "qserialport_zephyr_devices_p.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>

#include <string.h>

static bool is_uart(const struct device *dev)
{
    return DEVICE_API_IS(uart, dev) && device_is_ready(dev);
}

size_t qzephyr_serialport_devices(const struct device **out, size_t max)
{
    const struct device *devs;
    const size_t count = z_device_get_all_static(&devs);
    size_t n = 0;

    for (size_t i = 0; i < count && n < max; i++) {
        if (is_uart(&devs[i])) {
            out[n++] = &devs[i];
        }
    }
    return n;
}

const struct device *qzephyr_serialport_find(const char *name)
{
    const struct device *dev = device_get_binding(name);

    return dev && is_uart(dev) ? dev : NULL;
}
