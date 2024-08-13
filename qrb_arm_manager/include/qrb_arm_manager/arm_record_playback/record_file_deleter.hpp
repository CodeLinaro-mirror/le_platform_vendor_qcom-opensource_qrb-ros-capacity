// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__RECORD_FILE_DELETER_HPP_
#define QRB_ARM_MANAGER__RECORD_FILE_DELETER_HPP_

#include <memory>
#include "base/file_manager.hpp"

namespace qrb
{
namespace arm_manager
{
class RecordFileDeleter
{
public:
  RecordFileDeleter(uint8_t id, std::shared_ptr<FileManager> file_manager,
                    const std::string& arm_pose_file_suffix)
    : record_id_(id), file_manager_(file_manager), arm_pose_file_suffix_(arm_pose_file_suffix)
  {
  }
  bool delete_record_file();

private:
  uint8_t record_id_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  std::string arm_pose_file_suffix_;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__RECORD_FILE_DELETER_HPP_
