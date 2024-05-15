/* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc interface **/

#include "qti_qrc_common.h"

static int userial_to_tcio_baud(int cfg_baud)
{
    switch (cfg_baud) {
        case 115200:
            return B115200;
        case 57600:
            return B57600;
        case 19200:
            return B19200;
        case 9600:
            return B9600;
        case 2400:
            return B2400;
        case 1200:
            return B1200;
        default:
            fprintf(stderr, "Error: Invalid baudrate\n");
            exit(EXIT_FAILURE);
    }
}

static int qrc_serial_set_baud(int fd, uint32_t serial_baud)
{
	struct termios termios;
	int ret;
	ret = tcgetattr(fd, &termios);
	if (ret < 0) {
		fprintf(stderr, "Failed to get tty device attributes\n");
		return ret;
	}

	int tcio_baud = userial_to_tcio_baud(serial_baud);
	cfsetispeed(&termios, tcio_baud);
	cfsetospeed(&termios, tcio_baud);
	termios.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
	termios.c_oflag &= ~OPOST;
	termios.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	termios.c_cflag &= ~(CSIZE | PARENB);
	termios.c_cflag |= CS8;
	termios.c_cflag |= CRTSCTS;
	termios.c_cflag |= CLOCAL;
	termios.c_cflag &= ~CRTSCTS;

	ret = tcsetattr(fd, TCSANOW, &termios);
	if (ret < 0) {
		fprintf(stderr, "Failed to set tty device attributes\n");
		return ret;
	}
	return ret;
}

struct bus_device *qrc_serial_open(const char *qrc_dev, int baudrate)
{
	struct bus_device *serial_device = (struct bus_device *)malloc(sizeof(struct bus_device));;

	serial_device->fd = open(qrc_dev , O_RDWR|O_NONBLOCK);
	if (serial_device->fd < 0) {
		fprintf(stderr, "Failed to open QRC tty device\n");
		free(serial_device);
		return NULL;
	}

	int ret = qrc_serial_set_baud(serial_device->fd, baudrate);  //Set the baud rate
	if (ret < 0) {
		fprintf(stderr, "Failed to set tty device baud\n");
		close(serial_device->fd);
		free(serial_device);
		return NULL;
	}
	return serial_device;
}

static ssize_t qrc_serial_write(struct bus_device *serial_device, const char *data, size_t size)
{
	if (serial_device == NULL) {
		fprintf(stderr, "Failed to write, No initialization\n");
		return -1;
	}
	return write(serial_device->fd, data, size);
}

static ssize_t qrc_serial_read(struct bus_device *serial_device, char *data, size_t size)
{
	if (serial_device == NULL) {
		fprintf(stderr, "Failed to read, No initialization\n");
		return -1;
	}
	size_t bytes_available = 0;
	ioctl(serial_device->fd, FIONREAD, (int *)&bytes_available);
	if (bytes_available >= size) {
		return read(serial_device->fd, data, size);
	} else {
		return read(serial_device->fd, data, bytes_available);
	}
}

static int qrc_serial_fionread(struct bus_device *serial_device, int *arg)
{
	if (serial_device == NULL) {
		fprintf(stderr, "Failed to ioctl, No initialization\n");
		return -1;
	}
	return ioctl(serial_device->fd, FIONREAD, arg);
}

static int qrc_serial_tcflsh(struct bus_device *serial_device, unsigned long arg)
{
	if (serial_device == NULL) {
		fprintf(stderr, "Failed to ioctl, No initialization\n");
		return -1;
	}
	return ioctl(serial_device->fd, TCFLSH, arg);
}

static void qrc_serial_close(struct bus_device *serial_device)
{
	if (serial_device == NULL) {
		fprintf(stderr, "Warning: No initialization\n");
		return;
	}
	close(serial_device->fd);
	free(serial_device);
	serial_device = NULL;
}

struct qrc_hal_ops qrc_uart_ops = {
	.open		= qrc_serial_open,
	.close		= qrc_serial_close,
	.write		= qrc_serial_write,
	.read		= qrc_serial_read,
	.fionread	= qrc_serial_fionread,
	.tcflsh		= qrc_serial_tcflsh,
};
