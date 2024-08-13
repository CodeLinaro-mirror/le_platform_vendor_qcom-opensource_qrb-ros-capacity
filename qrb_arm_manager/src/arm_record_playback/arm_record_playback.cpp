// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_record_playback/arm_record_playback.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
ArmRecordPlayback::ArmRecordPlayback()
{
  this->file_manager_ = std::make_shared<FileManager>(this->folder_name_);
}

bool ArmRecordPlayback::start_arm_record(
    uint8_t commond, ActionUuid uuid, uint8_t record_id, uint32_t sample_rate,
    std::shared_ptr<ArmRecordPlaybackActionCallback> action_response_callback)
{
  auto arm_record_executor = std::make_shared<ArmRecordExecutor>(
      commond, record_id, sample_rate, uuid, this->file_manager_, this->arm_pose_file_suffix_,
      this->arm_pose_name_prefix_, action_response_callback);
  auto callback = std::bind(&ArmRecordExecutor::start_arm_record, arm_record_executor,
                            std::placeholders::_1, std::placeholders::_2);
  if (commond == RECORD_CMD_CONTROLLING) {
    return this->state_machine_instance.handle_state_machine_action_event(
        ArmServiceStateMachineEvent::ACTION_CLOSED_CONTROL_START,
        ActionCallback({ uuid, callback }));
  } else if (commond == RECORD_CMD_TEACHING) {
    return this->state_machine_instance.handle_state_machine_action_event(
        ArmServiceStateMachineEvent::ACTION_OPEN_CONTROL_START, ActionCallback({ uuid, callback }));
  }

  LOG(ERROR) << "invalid commond of starting arm record.";
  return false;
}

bool ArmRecordPlayback::start_arm_playback(
    ActionUuid uuid, uint8_t record_id,
    std::shared_ptr<ArmRecordPlaybackActionCallback> action_response_callback)
{
  auto arm_playback_executor = std::make_shared<ArmPlaybackExecutor>(
      record_id, uuid, this->file_manager_, this->arm_pose_file_suffix_,
      this->arm_pose_name_prefix_, action_response_callback);
  auto callback = std::bind(&ArmPlaybackExecutor::start_arm_playback, arm_playback_executor,
                            std::placeholders::_1, std::placeholders::_2);
  return this->state_machine_instance.handle_state_machine_action_event(
      ArmServiceStateMachineEvent::ACTION_CLOSED_CONTROL_START, ActionCallback({ uuid, callback }));
}

bool ArmRecordPlayback::delete_record_file(uint8_t record_id)
{
  auto record_file_deleter = std::make_shared<RecordFileDeleter>(record_id, this->file_manager_,
                                                                 this->arm_pose_file_suffix_);
  auto callback = std::bind(&RecordFileDeleter::delete_record_file, record_file_deleter);
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_FILE_CHANGE, ServiceCallback({ callback }));
}

bool ArmRecordPlayback::check_record_file(uint8_t record_id, std::vector<uint8_t>& valid_ids)
{
  auto record_file_checker =
      std::make_shared<RecordFileChecker>(record_id, this->file_manager_, valid_ids);
  auto callback = std::bind(&RecordFileChecker::check_record_file, record_file_checker);
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_FILE_CHECK, ServiceCallback({ callback }));
}

bool ArmRecordPlayback::stop_record_playback(ActionUuid uuid)
{
  return this->state_machine_instance.handle_state_machine_action_event(
      ArmServiceStateMachineEvent::ACTION_STOP, ActionCallback({ uuid, nullptr }));
}
}  // namespace arm_manager
}  // namespace qrb