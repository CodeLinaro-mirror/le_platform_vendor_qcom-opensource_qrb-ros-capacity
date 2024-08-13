// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/pose_file_deleter.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
bool PoseFileDeleter::delete_pose_file()
{
  bool result = false;
  if (this->file_manager_) {
    result = this->file_manager_->delete_id_file(this->pose_id_);
    if (result) {
      std::remove(this->file_manager_->get_file_path(this->point_cloud_file_suffix_, this->pose_id_)
                      .c_str());
      std::remove(
          this->file_manager_->get_file_path(this->arm_pose_file_suffix_, this->pose_id_).c_str());
    }
  } else {
    LOG(ERROR) << "pointer of file manager is nullptr.";
  }
  return result;
}
}  // namespace arm_manager
}  // namespace qrb