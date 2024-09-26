// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__TIMER_HPP_
#define QRB_ARM_MANAGER__TIMER_HPP_

#include <signal.h>
#include <time.h>
#include <stdint.h>

namespace qrb
{
namespace arm_manager
{
constexpr uint32_t SECOND_TO_NANO_CNT = 1000000000;
constexpr uint32_t SECOND_TO_MILLI_CNT = 1000;

class Timer
{
private:
  timer_t timer_;
  struct sigevent event_;
  struct itimerspec ts_;

public:
  Timer();
  ~Timer();
  bool start_timer(uint32_t value_period_ns, uint32_t interval_period_ns,
                   void (*timer_handler)(int));
  bool stop_timer();
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__TIMER_HPP_