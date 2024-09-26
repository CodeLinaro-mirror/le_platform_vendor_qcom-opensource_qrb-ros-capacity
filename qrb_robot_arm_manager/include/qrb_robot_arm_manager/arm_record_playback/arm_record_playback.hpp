// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_HPP_
#define QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_HPP_

#include "arm_record_playback/arm_record_playback_interface.hpp"
#include "arm_record_playback/arm_record_executor.hpp"
#include "arm_record_playback/arm_playback_executor.hpp"
#include "arm_record_playback/record_file_checker.hpp"
#include "arm_record_playback/record_file_deleter.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmRecordPlayback : public ArmRecordPlaybackBase
{
public:
  ArmRecordPlayback();

  bool start_arm_record(uint8_t commond, ActionUuid uuid, uint8_t record_id, uint32_t sample_rate,
                        std::shared_ptr<ArmRecordPlaybackActionCallback> callback);
  bool start_arm_playback(ActionUuid uuid, uint8_t record_id,
                          std::shared_ptr<ArmRecordPlaybackActionCallback> callback);
  bool delete_record_file(uint8_t record_id);
  bool check_record_file(uint8_t record_id, std::vector<uint8_t>& valid_ids);
  bool stop_record_playback(ActionUuid uuid);

private:
  StateMachineManager& state_machine_instance{ StateMachineManager::get_instance() };

  const std::string folder_name_ = "arm_record_data";
  const std::string arm_pose_file_suffix_ = "arm_pose.yaml";
  const std::string arm_pose_name_prefix_ = "joints_pose";
  std::shared_ptr<FileManager> file_manager_{ nullptr };
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_HPP_
