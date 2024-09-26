// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "glog/logging.h"
#include "base/log_helper.hpp"

namespace qrb
{
namespace arm_manager
{
ManipulatorControlManager& ManipulatorControlManager::get_instance()
{
  static ManipulatorControlManager instance;
  return instance;
}

bool ManipulatorControlManager::get_control_mode(ManipulatorGetControlMode& data)
{
  bool result = false;
  if (this->manipulator_mode_ != ManipulatorControlMode::ERROR) {
    result = this->manipulator_control_callback_.get_control_mode_callback(data);
    if (result) {
      // this->manipulator_mode_ = ManipulatorControlMode(data.mode);
    } else {
      LOG(INFO) << "get control mode failed.";
    }
  } else {
    LOG(INFO) << "rejected getting control mode in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::set_control_mode(ManipulatorSetControlMode& data)
{
  bool result = false;
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  if (this->manipulator_mode_ != ManipulatorControlMode::ERROR) {
    result = this->manipulator_control_callback_.set_control_mode_callback(data);
    if (result && data.result) {
      this->manipulator_mode_ = ManipulatorControlMode(data.mode);
    } else {
      LOG(INFO) << "set control mode failed.";
    }
  } else {
    LOG(INFO) << "rejected setting control mode in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::get_joint_pose(ManipulatorGetJointPose& data)
{
  bool result = false;
  if (this->manipulator_mode_ != ManipulatorControlMode::ERROR) {
    result = this->manipulator_control_callback_.get_joint_pose_callback(data);
  } else {
    LOG(INFO) << "rejected getting joint pose in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::move_joint_pose(ManipulatorMoveJointPose& data)
{
  bool result = false;
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  if (this->manipulator_mode_ == ManipulatorControlMode::CONTROLLING) {
    result = this->manipulator_control_callback_.move_joint_pose_callback(data);
  } else {
    LOG(INFO) << "rejected moving joint pose in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::get_tcp_pose(ManipulatorGetTcpPose& data)
{
  bool result = false;
  if (this->manipulator_mode_ != ManipulatorControlMode::ERROR) {
    result = this->manipulator_control_callback_.get_tcp_pose_callback(data);
  } else {
    LOG(INFO) << "rejected getting tcp pose in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::move_tcp_pose(ManipulatorMoveTcpPose& data)
{
  bool result = false;
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  if (this->manipulator_mode_ == ManipulatorControlMode::CONTROLLING) {
    result = this->manipulator_control_callback_.move_tcp_pose_callback(data);
  } else {
    LOG(INFO) << "rejected moving tcp pose in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::check_target_reachable(ManipulatorTargetReachable& data)
{
  bool result = false;
  if (this->manipulator_mode_ != ManipulatorControlMode::ERROR) {
    result = this->manipulator_control_callback_.check_target_reachable_callback(data);
  } else {
    LOG(INFO) << "rejected checking target reachable in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::get_claw_status(ManipulatorClawGetStatus& data)
{
  bool result = false;
  if (this->manipulator_mode_ != ManipulatorControlMode::ERROR) {
    result = this->manipulator_control_callback_.get_claw_status_callback(data);
  } else {
    LOG(INFO) << "rejected getting claw status in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}
bool ManipulatorControlManager::control_claw(ManipulatorClawControl& data)
{
  bool result = false;
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  if (this->manipulator_mode_ == ManipulatorControlMode::CONTROLLING) {
    result = this->manipulator_control_callback_.control_claw_callback(data);
  } else {
    LOG(INFO) << "rejected controlling claw in mode: "
              << StringUtil::manipulator_control_mode_to_string(this->manipulator_mode_);
  }
  return result;
}

void ManipulatorControlManager::handle_manipulator_error()
{
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  this->manipulator_mode_ = ManipulatorControlMode::ERROR;
}

bool ManipulatorControlManager::register_manipulator_control_callback(
    const ManipulatorControlCallback callback)
{
  this->manipulator_control_callback_ = callback;
  return true;
}

ManipulatorControlMode ManipulatorControlManager::get_manipulator_control_manager_mode()
{
  return this->manipulator_mode_;
}
}  // namespace arm_manager
}  // namespace qrb