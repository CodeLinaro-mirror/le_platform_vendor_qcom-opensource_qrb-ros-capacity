// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_INTERFACE_HPP_
#define QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_INTERFACE_HPP_

#include <memory>
#include "qrb_arm_manager/arm_record_playback/arm_record_playback_data_type.hpp"
#include "qrb_arm_manager/base/common.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmRecordPlaybackBase
{
public:
  virtual bool start_arm_record(uint8_t commond, ActionUuid uuid, uint8_t record_id,
                                uint32_t sample_rate,
                                std::shared_ptr<ArmRecordPlaybackActionCallback> callback) = 0;
  virtual bool start_arm_playback(ActionUuid uuid, uint8_t record_id,
                                  std::shared_ptr<ArmRecordPlaybackActionCallback> callback) = 0;
  virtual bool delete_record_file(uint8_t record_id) = 0;
  virtual bool check_record_file(uint8_t record_id, std::vector<uint8_t>& valid_ids) = 0;
  virtual bool stop_record_playback(ActionUuid uuid) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_RECORD_PLAYBACK_INTERFACE_HPP_