// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <cstdio>
#include <assert.h>
#include "pose_compensation/pose_compensation.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
PoseCompensation::PoseCompensation(PoseCompensationExecutorCallback callback)
{
  assert(callback.subscribe_point_cloud_msg != nullptr);
  assert(callback.send_amr_motion_msg != nullptr);
  this->point_cloud_subscriber_instance_.register_point_cloud_subscriber_callback(
      callback.subscribe_point_cloud_msg);
  this->amr_motion_controller_instance_.register_amr_motion_controller_callback(
      callback.send_amr_motion_msg);

  this->file_manager_ = std::make_shared<FileManager>(this->folder_name_);
}

bool PoseCompensation::save_pose_file(uint8_t pose_id)
{
  auto pose_file_saver = std::make_shared<PoseFileSaver>(
      pose_id, this->file_manager_, this->point_cloud_file_suffix_, this->arm_pose_file_suffix_);
  auto callback = std::bind(&PoseFileSaver::save_pose_file, pose_file_saver);
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_FILE_CHANGE, ServiceCallback({ callback }));
}

bool PoseCompensation::delete_pose_file(uint8_t pose_id)
{
  auto pose_file_deleter = std::make_shared<PoseFileDeleter>(
      pose_id, this->file_manager_, this->point_cloud_file_suffix_, this->arm_pose_file_suffix_);
  auto callback = std::bind(&PoseFileDeleter::delete_pose_file, pose_file_deleter);
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_FILE_CHANGE, ServiceCallback({ callback }));
}

bool PoseCompensation::check_pose_file(uint8_t pose_id, std::vector<uint8_t>& valid_ids)
{
  auto pose_file_checker =
      std::make_shared<PoseFileChecker>(pose_id, this->file_manager_, valid_ids);
  auto callback = std::bind(&PoseFileChecker::check_pose_file, pose_file_checker);
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_FILE_CHECK, ServiceCallback({ callback }));
}

bool PoseCompensation::start_pose_compensation(
    ActionUuid uuid, uint8_t pose_id,
    std::shared_ptr<PoseCompensationActionCallback> action_response_callback)
{
  auto pose_compensation_executor = std::make_shared<PoseCompensationExecutor>(
      pose_id, uuid, this->file_manager_, this->point_cloud_file_suffix_,
      this->arm_pose_file_suffix_, action_response_callback);
  auto callback =
      std::bind(&PoseCompensationExecutor::start_pose_compensation, pose_compensation_executor,
                std::placeholders::_1, std::placeholders::_2);
  return this->state_machine_instance.handle_state_machine_action_event(
      ArmServiceStateMachineEvent::ACTION_CLOSED_CONTROL_START, ActionCallback({ uuid, callback }));
}

bool PoseCompensation::stop_pose_compensation(ActionUuid uuid)
{
  return this->state_machine_instance.handle_state_machine_action_event(
      ArmServiceStateMachineEvent::ACTION_STOP, ActionCallback({ uuid, nullptr }));
}
}  // namespace arm_manager
}  // namespace qrb