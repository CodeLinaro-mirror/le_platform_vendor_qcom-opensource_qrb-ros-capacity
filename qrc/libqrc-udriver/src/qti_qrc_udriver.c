/* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc interface **/

#include "qti_qrc_hal.h"
#include "qti_qrc_common.h"

static int ops_num = 0;
enum bus_protocol_e {
    UART = 0,
    SPI,
    CAN,
    MAX
};

struct qrc_hal_struct {
    enum bus_protocol_e protocol;
    struct qrc_hal_ops *hal_ops;
};

struct qrc_hal_struct hal_list[3] = {
	{UART, &qrc_uart_ops},
	{SPI, NULL},
	{CAN, NULL}
};

struct bus_device *qrc_open(const char *qrc_dev, int arg)
{
	return hal_list[ops_num].hal_ops->open(qrc_dev, arg);
}

void qrc_close(struct bus_device *bus_device)
{
	hal_list[ops_num].hal_ops->close(bus_device);
}

ssize_t qrc_read(struct bus_device *bus_device, char *buffer, size_t size)
{
	return hal_list[ops_num].hal_ops->read(bus_device, buffer, size);
}

ssize_t qrc_write(struct bus_device *bus_device, const char *data, size_t length)
{
	return hal_list[ops_num].hal_ops->write(bus_device, data, length);
}

int qrc_fionread(struct bus_device *bus_device, int *arg)
{
	return hal_list[ops_num].hal_ops->fionread(bus_device, arg);
}

int qrc_tcflsh(struct bus_device *bus_device, unsigned long arg)
{
	return hal_list[ops_num].hal_ops->tcflsh(bus_device, arg);
}

int qrc_hal_reset(const char *gpiochip, int reset_gpio)
{
	struct gpiod_chip *chip = NULL;
	struct gpiod_line *line = NULL;
	int ret = 0;
	const char* consumer = NULL;

	chip = gpiod_chip_open(gpiochip);   //Open the GPIO chip
	if (!chip) {
		printf("Failed to open GPIO chip\n");
		ret = -1;
		goto cleanup;
	}

	line = gpiod_chip_get_line(chip, reset_gpio);   //Get the GPIO line
	if (!line) {
		printf("Failed to get GPIO line\n");
		ret = -1;
		goto cleanup;
	}

	consumer = gpiod_line_consumer(line);

	ret = gpiod_line_request_output(line, consumer, 0);
	if (ret < 0) {
		printf("Failed to request GPIO line as output\n");
		goto cleanup;
	}

	ret = gpiod_line_set_value(line, 1);
	if (ret < 0) {
		printf("Failed to set GPIO line value to high\n");
		goto cleanup;
	}

	usleep(100000); //Wait

	ret = gpiod_line_set_value(line, 0);
	if (ret < 0) {
		printf("Failed to set GPIO line value to low\n");
		goto cleanup;
	}

cleanup:
	if (line)
		gpiod_line_release(line);
	if (chip)
		gpiod_chip_close(chip);

	return ret;
}
