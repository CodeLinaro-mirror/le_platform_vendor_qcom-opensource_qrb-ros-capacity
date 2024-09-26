// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_HPP_

#include "pose_compensation/pose_compensation_executor.hpp"
#include "qrb_robot_arm_manager/pose_compensation/pose_compensation_interface.hpp"

namespace qrb
{
namespace arm_manager
{
class PoseCompensation : public PoseCompensationBase
{
public:
  PoseCompensation();

  bool save_pose_file(uint8_t pose_id);
  bool delete_pose_file(uint8_t pose_id);
  bool check_pose_file(uint8_t pose_id, std::vector<uint8_t>& valid_ids);
  bool start_pose_compensation(std::shared_ptr<StartPoseCompensationArg> arg);
  bool stop_pose_compensation(ActionUuid uuid);

  void
  register_point_cloud_subscriber(std::function<bool(pcl::PointCloud<pcl::PointXYZ>&)> callback);
  void register_amr_motion_controller(std::function<bool(const AmrMotionMsg&)> callback);

private:
  StateMachineManager& state_machine_instance_{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };
  PointCloudSubscriber& point_cloud_subscriber_instance_{ PointCloudSubscriber::get_instance() };
  AmrMotionController& amr_motion_controller_instance_{ AmrMotionController::get_instance() };
  bool save_pose_file_evt_handler_(std::any data);
  bool start_pose_compensation_evt_handler_(std::any data);
  void stop_pose_compensation_evt_handler_();
  std::shared_ptr<PoseCompensationExecutor> pose_compensation_executor_{ nullptr };

  const std::string folder_name_ = "pose_compensation_data";
  const std::string point_cloud_file_suffix_ = "point_cloud.pcb";
  const std::string arm_pose_file_suffix_ = "arm_pose.yaml";
  std::shared_ptr<FileManager> file_manager_{ nullptr };
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_HPP_
