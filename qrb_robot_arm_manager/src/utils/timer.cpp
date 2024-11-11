
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <functional>
#include "utils/timer.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
Timer::Timer()
{
  this->event_.sigev_value.sival_ptr = &(this->timer_);
  this->event_.sigev_notify = SIGEV_SIGNAL;
  this->event_.sigev_signo = SIGUSR1;
}
Timer::~Timer()
{
  timer_delete(this->timer_);
}

bool Timer::start_timer(uint32_t value_period_ns, uint32_t interval_period_ns,
                        void (*timer_handler)(int))
{
  signal(this->event_.sigev_signo, timer_handler);
  if (timer_create(CLOCK_REALTIME, &(this->event_), &(this->timer_))) {
    LOG(ERROR) << "create timer failed.";
    return false;
  }

  uint32_t interval_period_s = interval_period_ns / SECOND_TO_NANO_CNT;
  interval_period_ns %= SECOND_TO_NANO_CNT;
  uint32_t value_period_s = value_period_ns / SECOND_TO_NANO_CNT;
  value_period_ns %= SECOND_TO_NANO_CNT;
  this->ts_.it_value.tv_sec = value_period_s;
  this->ts_.it_value.tv_nsec = value_period_ns;
  this->ts_.it_interval.tv_sec = interval_period_s;
  this->ts_.it_interval.tv_nsec = interval_period_ns;

  if (timer_settime(this->timer_, 0, &(this->ts_), NULL)) {
    LOG(ERROR) << "create timer failed.";
    return false;
  }

  return true;
}

bool Timer::stop_timer()
{
  struct itimerspec ts = { { 0, 0 }, { 0, 0 } };
  return timer_settime(this->timer_, 0, &ts, NULL);
}
}  // namespace arm_manager
}  // namespace qrb
