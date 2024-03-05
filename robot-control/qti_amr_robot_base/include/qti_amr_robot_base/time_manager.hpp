// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROBOT_BASE__TIME_MANAGER_HPP_
#define ROBOT_BASE__TIME_MANAGER_HPP_

#include <bits/types/struct_timespec.h>

#include <condition_variable>
#include <future>
#include <memory>
#include <ostream>

#include "qrc_msg_management.h"

namespace qti_amr_robot_control
{
namespace robot_base
{
constexpr uint64_t NS_PER_S = 1000000000L;
constexpr uint64_t NS_PER_MS = 1000000L;

static struct timespec operator+(const timespec& lhs, const timespec& rhs);
static struct timespec operator-(const timespec& lhs, const timespec& rhs);
static std::ostream& operator<<(std::ostream& os, const timespec& ts);

class TimeManager
{
private:
  TimeManager();

public:
  TimeManager(const TimeManager&) = delete;
  TimeManager& operator=(const TimeManager&) = delete;
  TimeManager(const TimeManager&&) = delete;
  TimeManager& operator=(const TimeManager&&) = delete;

  static TimeManager& get_instance();

  bool test_transport_latency();
  bool need_time_sync();
  bool trigger_time_sync();

private:
  static void qrc_message_handle(struct qrc_pipe_s* pipe, void* data, std::size_t len, bool resp);
  struct timespec get_mcb_time();
  struct timespec get_rb5_time();

  struct qrc_pipe_s* pipe_ = nullptr;

  struct timespec mcb_time_;
  struct timespec transport_latency_ = { 0, 0 };

  std::mutex time_sync_mtx_;
  std::condition_variable time_loop_cond_;
  bool time_loop_received_ = false;
  bool get_time_received_ = false;
  bool set_time_received_ = false;
};

}  // namespace robot_base
}  // namespace qti_amr_robot_control

#endif  // ROBOT_BASE__TIME_MANAGER_HPP_
