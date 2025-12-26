/************************************************************************
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 *************************************************************************/

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#include "mcb_flash.h"
#include "xmodem.h"

int fd_qrc_g;
/* pthread solve timeout issue */
static int pthread_count = 0;
static pthread_t flash_id;

#define MCB_FLASH_RETRY (3)

static void * thread_callback_flash(void * arg)
{
  int * p_fd = (int *)arg;
  do_flash(p_fd, &pthread_count);
  return 0;
}

int mcb_qrc_open(char * dev_path);
void mcb_qrc_close(int fd);

static int do_flash_pthread(void * p)
{
  int retry = MCB_FLASH_RETRY;
  int chunk_count = 0;
  int kill_rc;
  bool try_sync = false;

  /* check if qrc is running. */
  fd_qrc_g = mcb_qrc_open(QRC_DEV);

  if (fd_qrc_g <= 0) {
    printf("open qrc device failed %s\n", QRC_DEV);
    mcb_qrc_close(fd_qrc_g);
    return -1;
  }

  if (pthread_create(&flash_id, NULL, thread_callback_flash, (void *)&fd_qrc_g)) {
    printf("create flash thread error\n");
    mcb_qrc_close(fd_qrc_g);
    return -1;
  }
  printf("created flash thread\n");

  /* check if count added. */

  while (retry > 0) {
    if (chunk_count < 200)
      sleep(19);  // check every 19s
    else
      sleep(3);

    kill_rc = pthread_kill(flash_id, 0);  // send check signal.
    /* check flash status */
    if (kill_rc == ESRCH) {
      printf("thread already quit\n\n");
      mcb_qrc_close(fd_qrc_g);
      return 0;
    }

    if  (kill_rc != 0 || pthread_count == FLASH_COUNT_DONE) {
      printf("signal = %d, flash thread exit\n\n",kill_rc);
      return 0;
    }

    if (pthread_count > chunk_count) {
      /* flash thread is alive */
      chunk_count = pthread_count;
      printf("\n\n main thread count  = %d\n", chunk_count);
      continue;
    }

    retry--;
    /* recreate flash thread */
    // exit present thread.
    pthread_cancel(flash_id);
    pthread_count = 0;
    chunk_count = 0;
    if (retry > 0 && pthread_create(&flash_id, NULL, thread_callback_flash, (void *)&fd_qrc_g)) {
      printf("create flash thread error\n");
      mcb_qrc_close(fd_qrc_g);
      return -1;
    }
  }

  mcb_qrc_close(fd_qrc_g);
  return 0;
}

typedef struct
{
  char * option_string;
  unsigned int opt_str_len;
  int (*action_func)(void * param);
  int is_param_needed;
} opt_func_map;

opt_func_map opt_func_list[] = {
  { "--help", (sizeof("--help") - 1), &print_help, 0 },
  { "--version", (sizeof("--version") - 1), &print_version, 0 },
  { "--reboot", (sizeof("--reboot") - 1), &do_reboot, 0 },
  { "--flash", (sizeof("--flash") - 1), &do_flash_pthread, 0 },
};

int main(int argc, char * argv[])
{
  unsigned int i;
  int count = 0;

  if (argc == 1 || argc >= 3) {
    usage();
    return 0;
  }

  for (i = 0; i < (sizeof(opt_func_list) / sizeof(opt_func_map)); i++) {
    if (!(strncmp(argv[1], opt_func_list[i].option_string, opt_func_list[i].opt_str_len))) {
      if (opt_func_list[i].is_param_needed == 1) {
        if (argv[2]) {
          opt_func_list[i].action_func(argv[2]);
        } else {
          usage();
        }
      } else {
        opt_func_list[i].action_func(NULL);
      }
      return 0;
    }
  }

  usage();

  return 0;
}
