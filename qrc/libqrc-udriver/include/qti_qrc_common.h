/* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc header **/

#ifndef __QTI_QRC_COMMON_H
#define __QTI_QRC_COMMON_H

#include "qti_qrc_hal.h"

struct qrc_hal_ops {
	struct bus_device *(*open)(const char *qrc_dev, int baudrate);
	void (*close)(struct bus_device *);
	ssize_t (*read)(struct bus_device *, char *, size_t);
	ssize_t (*write)(struct bus_device *, const char *, size_t);
	int (*fionread)(struct bus_device *, int *arg);
	int (*tcflsh)(struct bus_device *, unsigned long);
};

extern struct qrc_hal_ops qrc_uart_ops;

#endif



