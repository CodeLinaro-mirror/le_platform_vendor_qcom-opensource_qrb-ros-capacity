// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_HPP_
#define QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_HPP_

#include "arm_record_playback/arm_record_playback_interface.hpp"
#include "arm_record_playback/arm_record_executor.hpp"
#include "arm_record_playback/arm_playback_executor.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmRecordPlayback : public ArmRecordPlaybackBase
{
public:
  ArmRecordPlayback();

  bool start_arm_record(std::shared_ptr<StartArmRecordArg> arg);
  bool start_arm_playback(std::shared_ptr<StartArmPlaybackArg> arg);
  bool delete_record_file(uint8_t record_id);
  bool check_record_file(uint8_t record_id, std::vector<uint8_t>& valid_ids);
  bool stop_record_playback(ActionUuid uuid);

private:
  StateMachineManager& state_machine_instance_{ StateMachineManager::get_instance() };
  bool start_arm_record_evt_handler_(std::any data);
  bool start_arm_playback_evt_handler_(std::any data);
  void stop_record_playback_evt_handler();
  std::shared_ptr<ArmRecordExecutor> arm_record_executor_{ nullptr };
  std::shared_ptr<ArmPlaybackExecutor> arm_playback_executor_{ nullptr };
  const std::string folder_name_ = "arm_record_data";
  const std::string arm_pose_file_suffix_ = "arm_pose.yaml";
  const std::string arm_pose_name_prefix_ = "joints_pose";
  std::shared_ptr<FileManager> file_manager_{ nullptr };
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_HPP_
