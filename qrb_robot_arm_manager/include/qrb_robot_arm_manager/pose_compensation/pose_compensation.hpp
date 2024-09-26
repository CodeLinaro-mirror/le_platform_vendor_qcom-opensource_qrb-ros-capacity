// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_HPP_

#include "pose_compensation/pose_file_saver.hpp"
#include "pose_compensation/pose_file_deleter.hpp"
#include "pose_compensation/pose_file_checker.hpp"
#include "pose_compensation/pose_compensation_executor.hpp"
#include "qrb_arm_manager/pose_compensation/pose_compensation_interface.hpp"

namespace qrb
{
namespace arm_manager
{
class PoseCompensation : public PoseCompensationBase
{
public:
  PoseCompensation(PoseCompensationExecutorCallback callback);

  bool save_pose_file(uint8_t pose_id);
  bool delete_pose_file(uint8_t pose_id);
  bool check_pose_file(uint8_t pose_id, std::vector<uint8_t>& valid_ids);
  bool start_pose_compensation(ActionUuid uuid, uint8_t pose_id,
                               std::shared_ptr<PoseCompensationActionCallback> callback);
  bool stop_pose_compensation(ActionUuid uuid);

private:
  StateMachineManager& state_machine_instance{ StateMachineManager::get_instance() };
  PointCloudSubscriber& point_cloud_subscriber_instance_{ PointCloudSubscriber::get_instance() };
  AmrMotionController& amr_motion_controller_instance_{ AmrMotionController::get_instance() };

  const std::string folder_name_ = "pose_compensation_data";
  const std::string point_cloud_file_suffix_ = "point_cloud.pcb";
  const std::string arm_pose_file_suffix_ = "arm_pose.yaml";
  std::shared_ptr<FileManager> file_manager_{ nullptr };
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_HPP_
