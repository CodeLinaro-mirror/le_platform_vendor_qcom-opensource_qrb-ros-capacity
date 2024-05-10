// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qti_amr_robot_base/watchdog.hpp"

#include <chrono>

#include "charger_control_msg.h"
#include "client_control_msg.h"
#include "config_msg.h"
#include "emergency_msg.h"
#include "imu_msg.h"
#include "motion_msg.h"
#include "time_sync_msg.h"

namespace qti_amr_robot_control
{
namespace robot_base
{
Watchdog::Watchdog()
{
  // TODO(impl) receive qrc watch dog messages
}

Watchdog& Watchdog::get_instance()
{
  static Watchdog instance;
  return instance;
}

bool Watchdog::reset_robot_base()
{
  // TODO check result
  init_qrc_management();
  // TODO() workaround for pipe static create
  qrc_get_pipe(CONFIG_PIPE);
  qrc_get_pipe(TIME_SYNC_PIPE);
  qrc_get_pipe(IMU_PIPE);
  qrc_get_pipe(ODOM_PIPE);
  qrc_get_pipe(MOTION_PIPE);
  qrc_get_pipe(CLIENT_PIPE);
  qrc_get_pipe(EMERG_PIPE);
  qrc_get_pipe(CHARGER_PIPE);
  return true;
}

bool Watchdog::alive()
{
  if (!running_) {
    return false;
  }
  if (std::chrono::system_clock::now() - heartbeat_time_ > std::chrono::minutes(1)) {
    return false;
  }
  return true;
}

void Watchdog::watch() {}

bool Watchdog::shutdown_robot_base()
{
  return deinit_qrc_management();
}

}  // namespace robot_base
}  // namespace qti_amr_robot_control
