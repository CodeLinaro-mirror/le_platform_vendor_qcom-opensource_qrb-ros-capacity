// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_MANAGER_INTERFACE_HPP_
#define QRB_ARM_MANAGER__ARM_MANAGER_INTERFACE_HPP_

#include "qrb_arm_manager/base/common.hpp"
#include "qrb_arm_manager/manipulator_control_manager/manipulator_control_manager_interface.hpp"
#include "qrb_arm_manager/arm_manual_control/arm_manual_control_interface.hpp"
#include "qrb_arm_manager/arm_record_playback/arm_record_playback_interface.hpp"
#include "qrb_arm_manager/pose_compensation/pose_compensation_interface.hpp"
#include "qrb_arm_manager/system_status_monitor/system_status_monitor_interface.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmManager
{
public:
  static ArmManager& get_instance();
  void
  register_manipulator_control_callback(ManipulatorControlCallback manipulator_control_callback);
  std::shared_ptr<ArmManualControlBase> create_arm_manual_control_instance();
  std::shared_ptr<ArmRecordPlaybackBase> create_arm_record_playback_instance();
  std::shared_ptr<PoseCompensationBase>
  create_pose_compensation_instance(PoseCompensationExecutorCallback callback);
  std::shared_ptr<SystemStatusMonitorBase> create_system_status_monitor_instance();

private:
  ArmManager() {}
  ArmManager(const ArmManager&) = delete;
  ArmManager& operator=(const ArmManager&) = delete;
  bool init_flag{ false };
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__ARM_MANAGER_INTERFACE_HPP_