// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__SYSTEM_STATUS_MONITOR_HPP_
#define QRB_ARM_MANAGER__SYSTEM_STATUS_MONITOR_HPP_

#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "qrb_arm_manager/system_status_monitor/system_status_monitor_interface.hpp"

namespace qrb
{
namespace arm_manager
{
enum class AmrStatus
{
  INACTIVE,
  IDLE,
  READY,
  ON_AE,
  ON_P2P_NAV,
  P2P_NAV_WAIT,
  ON_FOLLOWPATH,
  FOLLOWPATH_WAIT,
  ON_RETURN_CHARGING,
  ON_ERROR
};

class SystemStatusMonitor : public SystemStatusMonitorBase
{
public:
  bool handle_amr_status(int state);
  bool handle_manipulator_exception(ManipulatorException exception);

private:
  StateMachineManager& state_machine_instance{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__SYSTEM_STATUS_MONITOR_HPP_