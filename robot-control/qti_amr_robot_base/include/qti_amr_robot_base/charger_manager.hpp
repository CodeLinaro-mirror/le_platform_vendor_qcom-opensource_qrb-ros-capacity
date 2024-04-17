// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROBOT_BASE__CHARGER_MANAGER_HPP_
#define ROBOT_BASE__CHARGER_MANAGER_HPP_

#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>

#include "qrc_msg_management.h"
#include "qti_amr_robot_base/exception.hpp"

namespace qti_amr_robot_control
{
namespace robot_base
{
enum class ChargerState
{
  unknown,
  idle = 1,
  searching,
  controlling,
  force_charging,
  charging,
  charge_done,
  error
};

struct PowerState
{
  ChargerState charger_state;
  float voltage;
  float current;
  uint32_t pile_stats;
  uint32_t is_charging;
};

enum class ChargerExceptionType
{
  VOLTAGE_ERROR = 1,
  CHARGING_CURRENT_ERROR,
  PILE_STAT_ERROR,
  IS_CHARGING_ERROR,
  GET_SPEED_ERROR,
  SM_STATE_ERROR,
  DEV_NOT_READY_ERROR,
  ENTER_EXCEPTION,
  GET_ALL_ERROR
};

class ChargerException : public Exception
{
public:
  ChargerException() : Exception(ExceptionType::charger) {}
};

class ChargerManager
{
private:
  ChargerManager();

public:
  ChargerManager(const ChargerManager&) = delete;
  ChargerManager& operator=(const ChargerManager&) = delete;
  ChargerManager(const ChargerManager&&) = delete;
  ChargerManager& operator=(const ChargerManager&&) = delete;

  static ChargerManager& get_instance();
  static void qrc_message_handle(void* data);

  void register_power_state_callback(std::function<void(const PowerState&)> cb);
  bool start_charging();
  bool stop_charging();

  bool get_voltage();
  bool get_current();
  bool get_pile_state();
  bool get_charger_state();
  bool get_power_state();

  void register_exception_callback(std::function<void(const ChargerException&)>);
  void register_pile_state_callback(std::function<void(const uint32_t)> cb);
  void register_charging_state_callback(std::function<void(const uint32_t)> cb);

private:
  struct qrc_pipe_s* pipe_ = nullptr;
  std::mutex msg_mtx_;
  std::condition_variable msg_cond_;
  bool start_charging_ack_ = false;
  bool stop_charging_ack_ = false;

  PowerState current_state_{};

  std::function<void(const PowerState&)> power_state_cb_{ nullptr };
  std::function<void(const ChargerException&)> exception_cb_{ nullptr };
  std::function<void(const uint32_t)> pile_stats_cb_{ nullptr };
  std::function<void(const uint32_t)> charging_state_cb_{ nullptr };
};
}  // namespace robot_base
}  // namespace qti_amr_robot_control

#endif  // ROBOT_BASE__CHARGER_MANAGER_HPP_
