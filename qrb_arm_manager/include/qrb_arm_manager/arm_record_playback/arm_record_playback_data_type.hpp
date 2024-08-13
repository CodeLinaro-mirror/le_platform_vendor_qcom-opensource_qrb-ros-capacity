// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_DATA_TYPE_HPP_
#define QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_DATA_TYPE_HPP_

#include <vector>
#include <chrono>
#include <functional>

namespace qrb
{
namespace arm_manager
{
#define RECORD_CMD_CONTROLLING (1)
#define RECORD_CMD_TEACHING (2)

#define MAX_RECORD_SAMPLE_RATE (100)

struct ArmRecordPlaybackFeedback
{
  std::chrono::milliseconds elapsed_time;
};

struct ArmRecordPlaybackActionCallback
{
  std::function<bool(ArmRecordPlaybackFeedback)> publish_feedback;
  std::function<bool(bool)> publish_result;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_DATA_TYPE_HPP_