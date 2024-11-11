// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__SYSTEM_STATUS_MONITOR_HPP_
#define QRB_ARM_MANAGER__SYSTEM_STATUS_MONITOR_HPP_

#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "qrb_robot_arm_manager/system_status_monitor/system_status_monitor_interface.hpp"

namespace qrb
{
namespace arm_manager
{
enum class AmrStatus
{
  IN_ACTIVE = 1,
  IDLE = 2,
  READY = 3,
  ON_AE = 4,
  ON_FOLLOW_PATH = 5,
  FOLLOW_PATH_WAIT = 6,
  ON_P2PNAV = 7,
  P2PNAV_WAIT = 8,
  ON_RETURN_CHARGING = 9,
  LOW_POWER_CHARGING = 10,
  ON_ERROR = 11,
  ON_ME = 12,
  ME_DONE = 13,
  LOCALIZATION = 14
};

class SystemStatusMonitor : public SystemStatusMonitorBase
{
public:
  bool handle_amr_status(int amr_status);
  bool handle_manipulator_exception(ManipulatorException exception);

private:
  StateMachineManager& state_machine_instance_{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__SYSTEM_STATUS_MONITOR_HPP_