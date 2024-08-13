// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_COMPENSATION_SAVER_HPP_
#define QRB_ARM_MANAGER__POSE_COMPENSATION_SAVER_HPP_

#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "base/file_manager.hpp"
#include "pose_compensation/point_cloud_subscriber.hpp"

namespace qrb
{
namespace arm_manager
{
class PoseFileSaver
{
public:
  PoseFileSaver(uint8_t id, std::shared_ptr<FileManager> file_manager,
                const std::string& point_cloud_file_suffix, const std::string& arm_pose_file_suffix)
    : pose_id_(id)
    , file_manager_(file_manager)
    , point_cloud_file_suffix_(point_cloud_file_suffix)
    , arm_pose_file_suffix_(arm_pose_file_suffix)
  {
  }
  bool save_pose_file();

private:
  ManipulatorControlManager& manipulator_control_manager_instance_{
    ManipulatorControlManager::get_instance()
  };
  PointCloudSubscriber& point_cloud_subscriber_instance_{ PointCloudSubscriber::get_instance() };
  uint8_t pose_id_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  std::string point_cloud_file_suffix_;
  std::string arm_pose_file_suffix_;
};

}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_COMPENSATION_SAVER_HPP_
