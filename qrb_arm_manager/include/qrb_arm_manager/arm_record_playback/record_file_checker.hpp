// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__RECORD_FILE_CHECKER_HPP_
#define QRB_ARM_MANAGER__RECORD_FILE_CHECKER_HPP_

#include <memory>
#include "base/file_manager.hpp"

namespace qrb
{
namespace arm_manager
{
class RecordFileChecker
{
public:
  RecordFileChecker(uint8_t id, std::shared_ptr<FileManager> file_manager,
                    std::vector<uint8_t>& valid_ids)
    : record_id_(id), file_manager_(file_manager), valid_ids_(valid_ids)
  {
  }
  bool check_record_file();

private:
  uint8_t record_id_;
  std::shared_ptr<FileManager> file_manager_{ nullptr };
  std::vector<uint8_t>& valid_ids_;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__RECORD_FILE_CHECKER_HPP_
