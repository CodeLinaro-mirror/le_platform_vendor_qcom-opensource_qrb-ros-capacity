// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_robot_base/time_manager.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>

#include "qrc_msg_management.h"
#include "qti_amr_robot_base/qrc_utils.hpp"
#include "time_sync_msg.h"

namespace qti_amr_robot_control
{
namespace robot_base
{
struct timespec operator+(const timespec& lhs, const timespec& rhs)
{
  timespec result;
  result.tv_sec = lhs.tv_sec + rhs.tv_sec;
  result.tv_nsec = lhs.tv_nsec + rhs.tv_nsec;
  if (result.tv_nsec >= NS_PER_S) {
    ++result.tv_sec;
    result.tv_nsec -= NS_PER_S;
  }
  return result;
}

timespec operator-(const timespec& lhs, const timespec& rhs)
{
  timespec result;
  result.tv_sec = lhs.tv_sec - rhs.tv_sec;
  result.tv_nsec = lhs.tv_nsec - rhs.tv_nsec;
  if (result.tv_nsec < 0) {
    --result.tv_sec;
    result.tv_nsec += NS_PER_S;
  }
  return result;
}

std::ostream& operator<<(std::ostream& os, const timespec& ts)
{
  os << "sec = " << ts.tv_sec << ", nsec = " << ts.tv_nsec;
  return os;
}

TimeManager::TimeManager()
{
  pipe_ = qrc_get_pipe(TIME_SYNC_PIPE);
  if (pipe_ == nullptr) {
    std::cerr << "get qrc pipe: " << TIME_SYNC_PIPE << " failed" << std::endl;
    return;
  }
  qrc_register_message_cb(pipe_, &TimeManager::qrc_message_handle);
}

TimeManager& TimeManager::get_instance()
{
  static TimeManager instance;
  return instance;
}

void TimeManager::qrc_message_handle(qrc_pipe_s*, void* data, std::size_t, bool)
{
  std::unique_lock<std::mutex> lock(get_instance().time_sync_mtx_);
  auto message = static_cast<struct time_sync_msg_s*>(data);
  switch (message->type) {
    case time_sync_msg_type_e::TIME_LOOP: {
      get_instance().time_loop_received_ = true;
      break;
    }
    case time_sync_msg_type_e::GET_TIME:
      std::cout << "TimeManager: QRC received GET_TIME." << std::endl;
      get_instance().get_time_received_ = true;
      get_instance().mcb_time_.tv_sec = message->sec;
      get_instance().mcb_time_.tv_nsec = (long)message->ns;
      break;
    case time_sync_msg_type_e::SET_TIME:
      std::cout << "TimeManager: QRC received SET_TIME." << std::endl;
      get_instance().set_time_received_ = true;
      break;
    default:
      std::cerr << "TimeManager: qrc message not valid, type: " << message->type << std::endl;
      QrcUtils::dump_message(data, sizeof(time_sync_msg_s));
      break;
  }
  lock.unlock();
  get_instance().time_loop_cond_.notify_one();
}

bool TimeManager::test_transport_latency()
{
  int time_loop_max = 10;
  int count = 0;

  sleep(3);
  struct time_sync_msg_s msg = {};
  msg.type = time_sync_msg_type_e::TIME_LOOP;

  qrc_require_pipe(pipe_);

  auto start = get_rb5_time();
  while (count++ < time_loop_max) {
    qrc_write_fast(pipe_, &msg, sizeof(msg));
    {
      std::unique_lock<std::mutex> lock(time_sync_mtx_);
      time_loop_cond_.wait(lock, [this] { return time_loop_received_; });
      time_loop_received_ = false;
    }
  }
  qrc_release_pipe(pipe_);

  auto end = get_rb5_time();

  auto diff = end - start;
  auto latency_ns = (diff.tv_sec * NS_PER_S + diff.tv_nsec) / time_loop_max / 2;
  transport_latency_.tv_sec = latency_ns / NS_PER_S;
  transport_latency_.tv_nsec = latency_ns % NS_PER_S;

  std::cout << "TimeManager: test_transport_latency, latency: " << transport_latency_ << std::endl;

  return true;
}

bool TimeManager::need_time_sync()
{
  auto mcb_time = get_mcb_time();
  auto rb5_time = get_rb5_time();
  auto diff = rb5_time - mcb_time - transport_latency_;

  // if diff > 10 ms
  long long diff_ns = (long long)diff.tv_sec * NS_PER_S + diff.tv_nsec;
  std::cout << "TimeManager: check time diff_ns: " << diff_ns << std::endl;

  if (llabs(diff_ns) > 10 * NS_PER_MS) {
    return true;
  }
  return false;
}

bool TimeManager::trigger_time_sync()
{
  struct time_sync_msg_s msg;
  msg.type = time_sync_msg_type_e::SET_TIME;

#ifdef ENABLE_TEST
  test_transport_latency();
#endif

  qrc_require_pipe(pipe_);

  struct timespec ts = get_rb5_time() + transport_latency_;
  msg.sec = ts.tv_sec;
  msg.ns = ts.tv_nsec;

  qrc_write_fast(pipe_, &msg, sizeof(msg));
  {
    std::unique_lock<std::mutex> lock(time_sync_mtx_);
    time_loop_cond_.wait(lock, [this] { return set_time_received_; });
    set_time_received_ = false;
  }
  qrc_release_pipe(pipe_);

  std::cout << "TimeManager: trigger_time_sync, sec:" << msg.sec << " ns:" << msg.ns << std::endl;

  return true;
}

struct timespec TimeManager::get_mcb_time()
{
  struct time_sync_msg_s msg;
  msg.type = time_sync_msg_type_e::GET_TIME;

  qrc_require_pipe(pipe_);
  qrc_write_fast(pipe_, &msg, sizeof(msg));
  {
    std::unique_lock<std::mutex> lock(time_sync_mtx_);
    time_loop_cond_.wait(lock, [this] { return get_time_received_; });
    get_time_received_ = false;
  }
  qrc_release_pipe(pipe_);

  std::cout << "TimeManager: get_mcb_time, " << mcb_time_ << std::endl;

  return mcb_time_;
}

struct timespec TimeManager::get_rb5_time()
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return ts;
}

}  // namespace robot_base
}  // namespace qti_amr_robot_control
