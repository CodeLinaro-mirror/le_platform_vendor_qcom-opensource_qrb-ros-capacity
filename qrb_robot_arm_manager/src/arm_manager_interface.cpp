// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <assert.h>
#include <filesystem>
#include "arm_manager_interface.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "arm_manual_control/arm_manual_control.hpp"
#include "arm_record_playback/arm_record_playback.hpp"
#include "pose_compensation/pose_compensation.hpp"
#include "system_status_monitor/system_status_monitor.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
ArmManager::ArmManager()
{
  this->init_glog();
  this->arm_manual_control_instance_ = std::make_shared<ArmManualControl>();
  this->arm_record_playback_instance_ = std::make_shared<ArmRecordPlayback>();
  this->pose_compensation_instance_ = std::make_shared<PoseCompensation>();
  this->system_status_monitor_instance_ = std::make_shared<SystemStatusMonitor>();
}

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
}

std::shared_ptr<ArmManualControlBase> ArmManager::get_arm_manual_control_instance()
{
  return this->arm_manual_control_instance_;
}

std::shared_ptr<ArmRecordPlaybackBase> ArmManager::get_arm_record_playback_instance()
{
  return this->arm_record_playback_instance_;
}

void ArmManager::register_point_cloud_subscriber_callback(
    std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> callback)
{
  assert(callback != nullptr);
  this->pose_compensation_instance_->register_point_cloud_subscriber(callback);
}

void ArmManager::register_amr_motion_controller_callback(
    std::function<bool(const AmrMotionMsg&)> callback)
{
  assert(callback != nullptr);
  this->pose_compensation_instance_->register_amr_motion_controller(callback);
}

std::shared_ptr<PoseCompensationBase> ArmManager::get_pose_compensation_instance()
{
  return this->pose_compensation_instance_;
}

std::shared_ptr<SystemStatusMonitorBase> ArmManager::get_system_status_monitor_instance()
{
  return this->system_status_monitor_instance_;
}

void ArmManager::init_glog()
{
  google::InitGoogleLogging("");
  google::SetStderrLogging(google::INFO);
  std::string glog_path = std::getenv("HOME");
  glog_path += default_data_path;
  glog_path += "/.glog";
  if (!std::filesystem::exists(glog_path) || !std::filesystem::is_directory(glog_path)) {
    LOG(INFO) << glog_path << " directory is not existed, creating...";
    if (!std::filesystem::create_directories(glog_path)) {
      std::cerr << "create directories failed." << std::endl;
    } else {
      std::string glog_prefix = glog_path + "/glog_";
      google::SetLogDestination(google::INFO, glog_prefix.c_str());
    }
    FLAGS_colorlogtostderr = true;
  }
}

}  // namespace arm_manager
}  // namespace qrb
