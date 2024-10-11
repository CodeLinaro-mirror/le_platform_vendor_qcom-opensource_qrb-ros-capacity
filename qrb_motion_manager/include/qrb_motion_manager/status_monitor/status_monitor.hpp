// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_MOTION_MANAGER__STATUS_MONITOR_HPP_
#define QRB_MOTION_MANAGER__STATUS_MONITOR_HPP_

#include <vector>
#include <mutex>

#include "qrb_motion_manager/common/common.hpp"
#include "qrb_motion_manager/motion_machine/motion_machine.hpp"

namespace qrb
{
namespace motion_manager
{

class StatusMonitor
{
public:
  StatusMonitor(std::shared_ptr<MotionMachine> machine);

  ~StatusMonitor();

  void update_navigation_status(bool status);

  void update_low_power_status(bool status);

  void update_charging_status(bool status);

  void update_diagnostic_status(bool status);

  bool get_navigation_status();


private:
  void update_abnormal_status(ABNORMAL_TYPE type, bool status);

  bool get_abnormal_status();

  std::shared_ptr<MotionMachine> machine_;
  std::map<ABNORMAL_TYPE, bool> status_map;
  std::mutex status_mtx_;
};

}  // namespace motion_manager
}  // namespace qrb

#endif  // QRB_MOTION_MANAGER__STATUS_MONITOR_HPP_