// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_INTERFACE_HPP_
#define QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_INTERFACE_HPP_

#include <memory>
#include <vector>
#include <chrono>
#include <functional>
#include "qrb_robot_arm_manager/utils/common.hpp"

namespace qrb
{
namespace arm_manager
{
constexpr uint32_t MAX_RECORD_SAMPLE_RATE = 100;

enum class ArmRecordCommand : uint8_t
{
  CMD_TEACHING_RECORD = 1,
  CMD_CONTROLLING_RECORD = 2
};

struct ArmRecordPlaybackFeedback
{
  std::chrono::milliseconds elapsed_time;
};

struct ArmRecordPlaybackActionCallback
{
  std::function<bool(ArmRecordPlaybackFeedback)> publish_feedback;
  std::function<bool(bool)> publish_result;
};

struct StartArmRecordArg
{
  uint8_t command;
  ActionUuid uuid;
  uint8_t record_id;
  uint32_t sample_rate;
  std::shared_ptr<ArmRecordPlaybackActionCallback> action_response_callback;
};

struct StartArmPlaybackArg
{
  ActionUuid uuid;
  uint8_t record_id;
  std::shared_ptr<ArmRecordPlaybackActionCallback> action_response_callback;
};

class ArmRecordPlaybackBase
{
public:
  virtual bool start_arm_record(std::shared_ptr<StartArmRecordArg> arg) = 0;
  virtual bool start_arm_playback(std::shared_ptr<StartArmPlaybackArg> arg) = 0;
  virtual bool delete_record_file(uint8_t record_id) = 0;
  virtual bool check_record_file(uint8_t record_id, std::vector<uint8_t>& valid_ids) = 0;
  virtual bool stop_record_playback(ActionUuid uuid) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_INTERFACE_HPP_