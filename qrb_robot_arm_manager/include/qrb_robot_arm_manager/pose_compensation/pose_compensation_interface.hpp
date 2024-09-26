// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_INTERFACE_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_INTERFACE_HPP_

#include <memory>
#include "qrb_arm_manager/base/common.hpp"
#include "qrb_arm_manager/pose_compensation/pose_compensation_data_type.hpp"

namespace qrb
{
namespace arm_manager
{
class PoseCompensationBase
{
public:
  virtual bool save_pose_file(uint8_t pose_id) = 0;
  virtual bool delete_pose_file(uint8_t pose_id) = 0;
  virtual bool check_pose_file(uint8_t pose_id, std::vector<uint8_t>& valid_ids) = 0;
  virtual bool
  start_pose_compensation(ActionUuid uuid, uint8_t pose_id,
                          std::shared_ptr<PoseCompensationActionCallback> callback) = 0;
  virtual bool stop_pose_compensation(ActionUuid uuid) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_INTERFACE_HPP_