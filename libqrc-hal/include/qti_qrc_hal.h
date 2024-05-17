/* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc header **/

#ifndef __QTI_QRC_HAL_H
#define __QTI_QRC_HAL_H

#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include "gpiod.h"
#include <stdint.h>

struct bus_device {
	int fd;				//file descriptor
};

struct bus_device *qrc_open(const char *qrc_dev, int arg);
void qrc_close(struct bus_device *bus_device);
ssize_t qrc_read(struct bus_device *bus_device, char *buffer, size_t size);
ssize_t qrc_write(struct bus_device *bus_device, const char *data, size_t length);
int qrc_fionread(struct bus_device *bus_device, int *arg);
int qrc_tcflsh(struct bus_device *bus_device, unsigned long arg);

int qrc_hal_reset(const char *gpiochip, int reset_gpio);

#endif



