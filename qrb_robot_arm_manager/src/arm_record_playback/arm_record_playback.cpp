// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_record_playback/arm_record_playback.hpp"
#include "glog/logging.h"

using namespace std::placeholders;

namespace qrb
{
namespace arm_manager
{
ArmRecordPlayback::ArmRecordPlayback()
{
  this->file_manager_ = std::make_shared<FileManager>(this->folder_name_);
  this->arm_record_executor_ = std::make_shared<ArmRecordExecutor>(
      this->file_manager_, this->arm_pose_file_suffix_, this->arm_pose_name_prefix_);
  this->arm_playback_executor_ = std::make_shared<ArmPlaybackExecutor>(
      this->file_manager_, this->arm_pose_file_suffix_, this->arm_pose_name_prefix_);

  ArmRecordPlaybackEvtHandler handler;
  handler.start_arm_record = std::bind(&ArmRecordPlayback::start_arm_record_evt_handler_, this, _1);
  handler.start_arm_playback =
      std::bind(&ArmRecordPlayback::start_arm_playback_evt_handler_, this, _1);
  handler.stop_record_playback =
      std::bind(&ArmRecordPlayback::stop_record_playback_evt_handler, this);
  this->state_machine_instance_.register_arm_record_playback_evt_handler(handler);
}

bool ArmRecordPlayback::start_arm_record_evt_handler_(std::any data)
{
  std::thread{ &ArmRecordExecutor::start_arm_record, this->arm_record_executor_,
               std::any_cast<std::shared_ptr<StartArmRecordArg>>(data) }
      .detach();
  return true;
}

bool ArmRecordPlayback::start_arm_playback_evt_handler_(std::any data)
{
  std::thread{ &ArmPlaybackExecutor::start_arm_playback, this->arm_playback_executor_,
               std::any_cast<std::shared_ptr<StartArmPlaybackArg>>(data) }
      .detach();
  return true;
}

void ArmRecordPlayback::stop_record_playback_evt_handler()
{
  this->arm_record_executor_->stop_arm_record();
  this->arm_playback_executor_->stop_arm_playback();
}

bool ArmRecordPlayback::start_arm_record(std::shared_ptr<StartArmRecordArg> arg)
{
  if (arg->command == (uint8_t)ArmRecordCommand::CMD_CONTROLLING_RECORD) {
    return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_START_ARM_CTL_RECORD,
                                                      arg);
  } else if (arg->command == (uint8_t)ArmRecordCommand::CMD_TEACHING_RECORD) {
    return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_START_ARM_TEACH_RECORD,
                                                      arg);
  }

  LOG(ERROR) << "invalid command of starting arm record.";
  return false;
}

bool ArmRecordPlayback::start_arm_playback(std::shared_ptr<StartArmPlaybackArg> arg)
{
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_START_ARM_PLAYBACK, arg);
}

bool ArmRecordPlayback::delete_record_file(uint8_t record_id)
{
  return this->file_manager_->delete_id_file(record_id);
}

bool ArmRecordPlayback::check_record_file(uint8_t record_id, std::vector<uint8_t>& valid_ids)
{
  return this->file_manager_->check_id_file(record_id, valid_ids);
}

bool ArmRecordPlayback::stop_record_playback(ActionUuid uuid)
{
  bool result = false;
  if (ACTION_UUID_EQUAL(uuid, this->arm_record_executor_->get_action_uuid())) {
    this->arm_record_executor_->stop_arm_record();
    result = true;
  }
  if (ACTION_UUID_EQUAL(uuid, this->arm_playback_executor_->get_action_uuid())) {
    this->arm_playback_executor_->stop_arm_playback();
    result = true;
  }
  return result;
}
}  // namespace arm_manager
}  // namespace qrb