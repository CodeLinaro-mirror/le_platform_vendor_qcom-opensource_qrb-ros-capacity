// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROBOT_BASE__WATCHDOG_HPP_
#define ROBOT_BASE__WATCHDOG_HPP_

#include <chrono>
#include <memory>

#include "qrc_msg_management.h"

namespace qti_amr_robot_control
{
namespace robot_base
{
class Watchdog
{
private:
  Watchdog();

public:
  Watchdog(const Watchdog&) = delete;
  Watchdog& operator=(const Watchdog&) = delete;
  Watchdog(const Watchdog&&) = delete;
  Watchdog& operator=(const Watchdog&&) = delete;

  static Watchdog& get_instance();

  bool reset_robot_base();
  bool shutdown_robot_base();
  bool alive();

private:
  void watch();
  struct qrc_pipe_s* pipe_ = nullptr;
  std::chrono::time_point<std::chrono::system_clock> heartbeat_time_;
  bool running_ = false;
};

}  // namespace robot_base
}  // namespace qti_amr_robot_control

#endif  // ROBOT_BASE__WATCHDOG_HPP_
