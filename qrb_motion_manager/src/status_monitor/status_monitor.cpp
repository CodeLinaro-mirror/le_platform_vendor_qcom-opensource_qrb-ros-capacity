// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_motion_manager/status_monitor/status_monitor.hpp"

namespace qrb
{
namespace motion_manager
{

StatusMonitor::StatusMonitor(std::shared_ptr<MotionMachine> machine)
  : machine_(machine)
{
  std::cout << "StatusMonitor  create" << std::endl;
}

StatusMonitor::~StatusMonitor()
{
  std::cout << "StatusMonitor  destroy" << std::endl;
}

void StatusMonitor::update_abnormal_status(ABNORMAL_TYPE type, bool status)
{
  std::unique_lock<std::mutex>lck(status_mtx_);
  std::cout << "StatusMonitor  update_abnormal_status, type:"
            << StringUtil::abnormal_type_to_string(type) << ", status:" << status << std::endl;

  bool old_status = get_abnormal_status();
  status_map[type] = status;
  bool current_status = get_abnormal_status();

  if (old_status != current_status) {
    if (current_status) {
      machine_->process_abnormal_command();
    } else {
      machine_->process_normal_command();
    }
  }
}

void StatusMonitor::update_navigation_status(bool status)
{
  std::cout << "StatusMonitor  update_navigation_status, status:" << status << std::endl;
  update_abnormal_status(ABNORMAL_TYPE::NAVIGATION, status);
}

void StatusMonitor::update_low_power_status(bool status)
{
  std::cout << "StatusMonitor  update_low_power_status, status:" << status << std::endl;
  update_abnormal_status(ABNORMAL_TYPE::LOW_POWER, status);
}

void StatusMonitor::update_charging_status(bool status)
{
  std::cout << "StatusMonitor  update_charging_status, status:" << status << std::endl;
  update_abnormal_status(ABNORMAL_TYPE::CHARGING, status);
}

void StatusMonitor::update_diagnostic_status(bool status)
{
  std::cout << "StatusMonitor  update_diagnostic_status, status:" << status << std::endl;
  update_abnormal_status(ABNORMAL_TYPE::DIAGNOSTIC, status);
}

bool StatusMonitor::get_navigation_status()
{
  std::unique_lock<std::mutex>lck(status_mtx_);
  return status_map[ABNORMAL_TYPE::NAVIGATION];
}

bool StatusMonitor::get_abnormal_status()
{
  std::cout << "AbnormalStatus  get_abnormal_status" << std::endl;
  std::map<ABNORMAL_TYPE, bool>::iterator iter;
  for (iter = status_map.begin(); iter != status_map.end(); ++iter) {
    if (iter->second) {
        return true;
    }
  }
  return false;
}

}  // namespace motion_manager
}  // namespace qrb

