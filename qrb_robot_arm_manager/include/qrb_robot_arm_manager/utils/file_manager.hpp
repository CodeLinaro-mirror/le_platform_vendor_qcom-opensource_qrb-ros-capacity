// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__FILE_MANAGER_HPP_
#define QRB_ARM_MANAGER__FILE_MANAGER_HPP_

#include <string>
#include <vector>
#include <shared_mutex>
#include <unordered_set>

namespace qrb
{
namespace arm_manager
{
class FileManager
{
private:
  const std::string hash_file_name = "files_saved_hash";
  const std::string file_format = ".yaml";
  std::string file_root_path;
  std::string folder_path;
  std::string hash_file_path;
  std::shared_mutex mutex_;

  bool load_sequence_data_(const std::string& file_path, const std::string& seq_name,
                           std::unordered_set<std::string>& hash);
  bool save_sequence_data_(const std::string& file_path, const std::string& seq_name,
                           const std::unordered_set<std::string>& hash);

public:
  FileManager(const std::string& folder_name);
  bool save_id_file(uint8_t id);
  bool delete_id_file(uint8_t id);
  bool check_id_file(uint8_t id, std::vector<uint8_t>& valid_ids);
  std::string get_file_path(const std::string& file_suffix, uint8_t id);
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__FILE_MANAGER_HPP_