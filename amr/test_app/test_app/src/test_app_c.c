/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <stdio.h>
#include "../include/amr_manager_c.h"
#include <unistd.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <sys/un.h>

#define WINDOW_WIDTH 1200
#define WINDOW_HEIGHT 700

#define BUTTON_START_X 10
#define BUTTON_START_Y 10
#define BUTTON_INTERVAL_X 500
#define BUTTON_INTERVAL_Y 50

#define INPUT_TEXT_SIZE 1024

static void call_init_amr_api()
{
}

static void call_release_amr_api()
{
}

void loadlib()
{
}

int main(int argc, char **argv)
{
  int result;

  g_print("Starting\n");
  loadlib();

  return result;
}