// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <assert.h>
#include "arm_manager_interface.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "arm_manual_control/arm_manual_control.hpp"
#include "arm_record_playback/arm_record_playback.hpp"
#include "pose_compensation/pose_compensation.hpp"
#include "system_status_monitor/system_status_monitor.hpp"

namespace qrb
{
namespace arm_manager
{
ArmManager& ArmManager::get_instance()
{
  static ArmManager instance;
  return instance;
}

void ArmManager::register_manipulator_control_callback(
    ManipulatorControlCallback manipulator_control_callback)
{
  assert(manipulator_control_callback.get_control_mode_callback != nullptr);
  assert(manipulator_control_callback.set_control_mode_callback != nullptr);
  assert(manipulator_control_callback.get_joint_pose_callback != nullptr);
  assert(manipulator_control_callback.move_joint_pose_callback != nullptr);
  assert(manipulator_control_callback.get_tcp_pose_callback != nullptr);
  assert(manipulator_control_callback.move_tcp_pose_callback != nullptr);
  assert(manipulator_control_callback.check_target_reachable_callback != nullptr);
  assert(manipulator_control_callback.get_claw_status_callback != nullptr);
  assert(manipulator_control_callback.control_claw_callback != nullptr);

  ManipulatorControlManager& manipulator_control_manager{
    ManipulatorControlManager::get_instance()
  };
  manipulator_control_manager.register_manipulator_control_callback(manipulator_control_callback);
  this->init_flag = true;
}

std::shared_ptr<ArmManualControlBase> ArmManager::create_arm_manual_control_instance()
{
  assert(this->init_flag == true);
  return std::make_shared<ArmManualControl>();
}

std::shared_ptr<ArmRecordPlaybackBase> ArmManager::create_arm_record_playback_instance()
{
  assert(this->init_flag == true);
  return std::make_shared<ArmRecordPlayback>();
}

std::shared_ptr<PoseCompensationBase>
ArmManager::create_pose_compensation_instance(PoseCompensationExecutorCallback callback)
{
  assert(this->init_flag == true);
  return std::make_shared<PoseCompensation>(callback);
}

std::shared_ptr<SystemStatusMonitorBase> ArmManager::create_system_status_monitor_instance()
{
  return std::make_shared<SystemStatusMonitor>();
}
}  // namespace arm_manager
}  // namespace qrb
