// Copyright (C) 2026 The Qt Company Ltd.
// SPDX-License-Identifier: LicenseRef-Qt-Commercial OR LGPL-3.0-only OR GPL-2.0-only OR GPL-3.0-only

#ifndef QSERIALPORT_ZEPHYR_DEVICES_P_H
#define QSERIALPORT_ZEPHYR_DEVICES_P_H

//
//  W A R N I N G
//  -------------
//
// This file is not part of the Qt API. It exists purely as an
// implementation detail. This header file may change from version to
// version without notice, or even be removed.
//
// We mean it.
//

// The UART devices of the firmware, for qserialport_zephyr.cpp. In C:
// DEVICE_API_IS() declares the bounds of the linker section of UART drivers
// inside the macro, and in a C++ function those declarations would get C++
// linkage and not link.

#include <stddef.h>

struct device;

#ifdef __cplusplus
extern "C" {
#endif

// Up to max ready UART devices into out; returns how many.
size_t qzephyr_serialport_devices(const struct device **out, size_t max);
// The ready UART device of that name, or NULL.
const struct device *qzephyr_serialport_find(const char *name);

#ifdef __cplusplus
}
#endif

#endif // QSERIALPORT_ZEPHYR_DEVICES_P_H
