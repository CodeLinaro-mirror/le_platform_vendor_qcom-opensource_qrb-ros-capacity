// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__POSE_FILE_DELETER_HPP_
#define QRB_ARM_MANAGER__POSE_FILE_DELETER_HPP_

#include <memory>
#include "base/file_manager.hpp"

namespace qrb
{
namespace arm_manager
{
class PoseFileDeleter
{
public:
  PoseFileDeleter(uint8_t id, std::shared_ptr<FileManager> file_manager,
                  const std::string& point_cloud_file_suffix,
                  const std::string& arm_pose_file_suffix)
    : pose_id_(id)
    , file_manager_(file_manager)
    , point_cloud_file_suffix_(point_cloud_file_suffix)
    , arm_pose_file_suffix_(arm_pose_file_suffix)
  {
  }
  bool delete_pose_file();

private:
  uint8_t pose_id_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  std::string point_cloud_file_suffix_;
  std::string arm_pose_file_suffix_;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__POSE_FILE_DELETER_HPP_
