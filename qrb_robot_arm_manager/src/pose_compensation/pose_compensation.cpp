// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <cstdio>
#include <assert.h>
#include <filesystem>
#include "pcl/io/pcd_io.h"
#include "opencv2/opencv.hpp"
#include "pose_compensation/pose_compensation.hpp"
#include "glog/logging.h"

using namespace std::placeholders;

namespace qrb
{
namespace arm_manager
{
PoseCompensation::PoseCompensation()
{
  this->file_manager_ = std::make_shared<FileManager>(this->folder_name_);
  this->pose_compensation_executor_ = std::make_shared<PoseCompensationExecutor>(
      this->file_manager_, this->point_cloud_file_suffix_, this->arm_pose_file_suffix_);

  PoseCompensationEvtHandler handler;
  handler.save_pose_file = std::bind(&PoseCompensation::save_pose_file_evt_handler_, this, _1);
  handler.start_pose_compensation =
      std::bind(&PoseCompensation::start_pose_compensation_evt_handler_, this, _1);
  handler.stop_pose_compensation =
      std::bind(&PoseCompensation::stop_pose_compensation_evt_handler_, this);
  this->state_machine_instance_.register_pose_compensation_evt_handler(handler);
}

bool PoseCompensation::save_pose_file_evt_handler_(std::any data)
{
  auto pose_id = std::any_cast<uint8_t>(data);

  std::vector<uint8_t> valid_ids;
  if (pose_id <= 0 || !this->file_manager_->check_id_file(pose_id, valid_ids) ||
      !valid_ids.empty()) {
    LOG(ERROR) << "check id file failed or id file has been saved.";
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ> point_cloud;
  if (!this->point_cloud_subscriber_instance_.get_point_cloud(point_cloud)) {
    LOG(ERROR) << "get point cloud failed.";
    return false;
  }

  auto point_cloud_file_path =
      this->file_manager_->get_file_path(this->point_cloud_file_suffix_, pose_id);
  if (std::filesystem::exists(point_cloud_file_path)) {
    std::filesystem::remove(point_cloud_file_path);
  }
  pcl::io::savePCDFile(point_cloud_file_path, point_cloud, true);

  ManipulatorGetTcpPose pose;
  pose.manipulator_id = DEFAULT_MANIPULATOR_ID;
  if (!this->manipulator_control_manager_instance_.get_tcp_pose(pose) || !pose.result) {
    LOG(ERROR) << "get arm pose failed.";
    return false;
  }

  auto arm_pose_file_path =
      this->file_manager_->get_file_path(this->arm_pose_file_suffix_, pose_id);
  if (std::filesystem::exists(arm_pose_file_path)) {
    std::filesystem::remove(arm_pose_file_path);
  }
  cv::FileStorage file(arm_pose_file_path, cv::FileStorage::WRITE);
  if (file.isOpened()) {
    file << "position_x" << pose.tcp_pose.position_x;
    file << "position_y" << pose.tcp_pose.position_y;
    file << "position_z" << pose.tcp_pose.position_z;
    file << "orientation_x" << pose.tcp_pose.orientation_x;
    file << "orientation_y" << pose.tcp_pose.orientation_y;
    file << "orientation_z" << pose.tcp_pose.orientation_z;
    file << "orientation_w" << pose.tcp_pose.orientation_w;
    file.release();
  } else {
    LOG(ERROR) << "open file failed.";
    return false;
  }

  return this->file_manager_->save_id_file(pose_id);
}

bool PoseCompensation::start_pose_compensation_evt_handler_(std::any data)
{
  std::thread{ &PoseCompensationExecutor::start_pose_compensation,
               this->pose_compensation_executor_,
               std::any_cast<std::shared_ptr<StartPoseCompensationArg>>(data) }
      .detach();
  return true;
}

void PoseCompensation::stop_pose_compensation_evt_handler_()
{
  this->pose_compensation_executor_->stop_pose_compensation();
}

bool PoseCompensation::start_pose_compensation(std::shared_ptr<StartPoseCompensationArg> arg)
{
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_START_POSE_COMPENSATION,
                                                    arg);
}

bool PoseCompensation::stop_pose_compensation(ActionUuid uuid)
{
  bool result = false;
  if (ACTION_UUID_EQUAL(uuid, this->pose_compensation_executor_->get_action_uuid())) {
    this->pose_compensation_executor_->stop_pose_compensation();
    result = true;
  }
  return result;
}

bool PoseCompensation::save_pose_file(uint8_t pose_id)
{
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_SAVE_POSE_FILE, pose_id);
}

bool PoseCompensation::delete_pose_file(uint8_t pose_id)
{
  return this->file_manager_->delete_id_file(pose_id);
}

bool PoseCompensation::check_pose_file(uint8_t pose_id, std::vector<uint8_t>& valid_ids)
{
  return this->file_manager_->check_id_file(pose_id, valid_ids);
}

void PoseCompensation::register_point_cloud_subscriber(
    std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> callback)
{
  this->point_cloud_subscriber_instance_.register_point_cloud_subscriber_callback(callback);
}

void PoseCompensation::register_amr_motion_controller(
    std::function<bool(const AmrMotionMsg&)> callback)
{
  this->amr_motion_controller_instance_.register_amr_motion_controller_callback(callback);
}
}  // namespace arm_manager
}  // namespace qrb