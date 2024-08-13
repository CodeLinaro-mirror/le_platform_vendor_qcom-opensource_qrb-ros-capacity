// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "pose_compensation/pose_file_checker.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
bool PoseFileChecker::check_pose_file()
{
  bool result = false;
  if (this->file_manager_) {
    result = this->file_manager_->check_id_file(this->pose_id_, this->valid_ids_);
  } else {
    LOG(ERROR) << "pointer of file manager is nullptr.";
  }
  return result;
}
}  // namespace arm_manager
}  // namespace qrb