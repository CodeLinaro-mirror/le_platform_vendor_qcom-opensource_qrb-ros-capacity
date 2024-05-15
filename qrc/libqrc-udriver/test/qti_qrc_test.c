/* Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <string.h>
#include "qti_qrc_hal.h"
#include <stdio.h>
#include <getopt.h>
#include <stdlib.h>
#include <time.h>

#define MAX_DATA_LEN  100

static struct option long_options[] = {
	{"dev", required_argument, 0, 'd'},
	{"gpiochip", required_argument, 0, 'g'},
	{"reset_gpio", required_argument, 0, 'r'},
	{"baudrate", required_argument, 0, 'b'},
	{"help", required_argument, 0, 'h'},
	{0, 0, 0, 0}
};

void usage() {
	printf("Usage: ./qti_qrc_test [options]\n");
	printf("Options:\n");
	printf("  -d, --dev=DEVICE     Serial device node\n");
	printf("  -b, --baudrate=BAUD  Baud rate\n");
	printf("  -g, --gpiochip=GPIOCHIP  GPIO chip device node\n");
	printf("  -r, --reset_gpio=PIN Reset GPIO pin\n");
}

void generate_random_string(char *str, size_t len) {
	const char charset[] = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
	const size_t charset_len = strlen(charset);

	for (size_t i = 0; i < len - 1; i++) {
		str[i] = charset[rand() % charset_len];
	}
	str[len - 1] = '\0';
}

int main(int argc, char** argv)
{
	const char *dev = NULL;
	const char *gpiochip = NULL;
	int reset_gpio = -1;
	int baudrate = -1;
	int ret;
	int option_index = 0;

	while ((ret = getopt_long(argc, argv, "d:g:r:b:", long_options, &option_index)) != -1) {
		switch (ret) {
			case 'd':
				dev = optarg;
				break;
			case 'g':
				gpiochip = optarg;
				break;
			case 'r':
				reset_gpio = atoi(optarg);
				break;
			case 'b':
				baudrate = atoi(optarg);
				break;
			case '?':
				usage();
				exit(EXIT_FAILURE);
			default:
				usage();
				exit(EXIT_FAILURE);
		}
	}

	if (!dev || !gpiochip || (reset_gpio== -1) || (baudrate == -1)) {
		fprintf(stderr, "Error: Missing required options.\n");
		usage();
		exit(EXIT_FAILURE);
	}

	bool initialized = false;
	struct bus_device *bus_device = qrc_open(dev, baudrate);
	if (bus_device == NULL) {
		fprintf(stderr, "Failed to open device\n");
		return -1;
	}

	initialized = true;
	char rx_buffer[MAX_DATA_LEN];
	ssize_t num = -1;
	char tx_buffer[MAX_DATA_LEN];
	size_t length = MAX_DATA_LEN;
	char str[10] = {0};
	char option;
	ssize_t sum;

	srand(time(NULL));

	while (1) {
		printf("Please select an operation:\n");
		printf("1 :Write and Read test\n");
		printf("2 :FIONREAD and TCFLSH test\n");
		printf("3 :Stability test\n");
		printf("4 :Reset test\n");
		printf("c :Exit\n");
		printf("Enter your choice: ");
		option = 0;
		fgets(str, sizeof(str), stdin);
		sscanf(str, "%c", &option);

		switch (option) {
			case '1':
				printf("\nstart write and read test\n");
				if (initialized == false) {
					bus_device = qrc_open(dev, baudrate);
					if (bus_device == NULL) {
						fprintf(stderr, "Failed to open device\n");
						exit(EXIT_SUCCESS);
					}
					initialized = true;
				}
				generate_random_string(tx_buffer, length);
				num = qrc_write(bus_device, tx_buffer, length);
				if (num == -1) {
					fprintf(stderr, "Failed to write data\n");
					break;
				} else {
					printf("tx_buffer:%s, num = %zd\n", tx_buffer, num);
				}
				num = -1;
				sum = 0;
				while (num == -1 || num == 0) {		//Wait to receive data
					num = qrc_read(bus_device, rx_buffer, length);
					if (num) {
						printf("read_buffer:%s, num = %zd\n", rx_buffer, num);
						if (strncmp(rx_buffer, &tx_buffer[sum], num)) {
							fprintf(stderr, "Failed! The sent and received buffers are different\n");
							break;
						}
						sum += num;
						num = -1;
						printf("The total number of bytes received:%zd\n",sum);
					}
					if (sum == length)
						break;
				}
				printf("Successful!Pass write and read test\n\n");
				break;
			case '2':
				printf("\nstart FIONREAD and TCFLSH test\n");
				int bytes_available = 0;
				if (initialized == false) {
					bus_device = qrc_open(dev, baudrate);
					if (bus_device == NULL) {
						fprintf(stderr, "Failed to open device\n");
						exit(EXIT_SUCCESS);
					}
					initialized = true;
				}
				generate_random_string(tx_buffer, length);
				num = qrc_write(bus_device, tx_buffer, length);
				if (num == -1) {
					fprintf(stderr, "Failed to write data\n");
					break;
				} else {
					printf("tx_buffer:%s, num = %zd\n", tx_buffer, num);
				}
				while (bytes_available != length){	//Wait to receive data
					int temp = bytes_available;
					qrc_fionread(bus_device, &bytes_available);
					if (bytes_available != temp)
						printf("bytes_available: %d\n", bytes_available);
				}
				printf("execute tcflsh\n");
				if (qrc_tcflsh(bus_device, TCIOFLUSH) == -1) {
					printf("Fail to TCIOFLUSH\n");
					return 1;
				}
				if (qrc_fionread(bus_device, &bytes_available) == -1) {
					printf("Fail to get available bytes\n");
					return 1;
				}
				printf("bytes_available: %d\n", bytes_available);
				if (bytes_available == 0)
					printf("Successful!Pass FIONREAD and TCFLSH test\n\n");
				break;
			case '3':
				int count = 0;
				int i = 1;
				if (initialized == true) {
					qrc_close(bus_device);
					initialized = false;
				}
				printf("\nstart stability test\n");
				sum = 0;
				while(count < 50) {
					bus_device = qrc_open(dev, baudrate);
					generate_random_string(tx_buffer, length);
					num = qrc_write(bus_device, tx_buffer, length);
					if (num == -1) {
						fprintf(stderr, "Failed to write data\n");
						break;
					}
					num = -1;
					while (num == -1 || num == 0) {		//Wait to receive data
						num = qrc_read(bus_device, rx_buffer, length);
						if (num) {
							if (strncmp(rx_buffer, &tx_buffer[sum-(i-1)*length], num)) {
								fprintf(stderr, "Failed! The sent and received buffers are different\n");
								break;
							}
							sum += num;
							num = -1;
						}
						if (sum == i * length) {
							i += 1;
							break;
						}
					}
					printf("The total number of bytes received:%zd\n",sum);

					qrc_close(bus_device);
					usleep(500000);
					count ++;
				}
				printf("Successful! Pass stability test\n\n");
				break;
			case '4':
				printf("\nstart reset test\n");
				if (initialized == true) {
					qrc_close(bus_device);
					initialized = false;
				}
				qrc_hal_reset(gpiochip, reset_gpio);
				printf("reset\n");
				break;
			case 'c':
				printf("Exiting program...\n");
				exit(EXIT_SUCCESS);
			default:
				printf("Invalid option! Please try again.\n\n");
		}

	}

	return 0;
}


