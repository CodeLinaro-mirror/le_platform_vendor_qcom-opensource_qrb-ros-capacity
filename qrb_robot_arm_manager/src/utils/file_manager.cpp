// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "utils/file_manager.hpp"

#include <algorithm>
#include <filesystem>

#include "glog/logging.h"
#include "opencv2/core.hpp"
#include "utils/common.hpp"

namespace fs = std::filesystem;

namespace qrb
{
namespace arm_manager
{
FileManager::FileManager(const std::string & folder_name)
{
  this->file_root_path = std::getenv("HOME");
  this->file_root_path += default_data_path;  // default path
  this->folder_path = this->file_root_path + "/" + folder_name + "/";
  if (!fs::exists(this->folder_path) || !fs::is_directory(this->folder_path)) {
    LOG(INFO) << "directory is not existed, creating...";
    if (!fs::create_directories(this->folder_path)) {
      LOG(ERROR) << "create directories failed.";
      this->folder_path = this->file_root_path;
    }
  }
  this->hash_file_path = this->folder_path + this->hash_file_name + this->file_format;
  if (!fs::exists(this->hash_file_path)) {
    std::unordered_set<std::string> hash{};
    this->save_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
  }
}

bool FileManager::load_sequence_data_(const std::string & file_path,
    const std::string & seq_name,
    std::unordered_set<std::string> & hash)
{
  cv::FileStorage file(file_path, cv::FileStorage::READ);
  if (!file.isOpened()) {
    LOG(ERROR) << "open hash file failed.";
    return false;
  }
  cv::FileNode node = file[seq_name];
  if (node.type() == cv::FileNode::SEQ) {
    for (const auto & elem : node) {
      hash.insert((std::string)elem);
    }
  }
  file.release();
  return true;
}

bool FileManager::save_sequence_data_(const std::string & file_path,
    const std::string & seq_name,
    const std::unordered_set<std::string> & hash)
{
  cv::FileStorage file(file_path, cv::FileStorage::WRITE);
  if (!file.isOpened()) {
    LOG(ERROR) << "open hash file failed.";
    return false;
  }
  file << seq_name << "[";
  for (const auto & id : hash) {
    file << id;
  }
  file << "]";
  file.release();
  return true;
}

bool FileManager::save_id_file(uint8_t id)
{
  bool result = false;
  std::unique_lock<std::shared_mutex> lock(this->mutex_);
  std::unordered_set<std::string> hash;
  result = this->load_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
  if (result) {
    if (id == 0) {
      LOG(WARNING) << "invalid file id to save: 0.";
    } else if (hash.find(std::to_string(id)) != hash.end()) {
      LOG(WARNING) << "id file: " << (int)id << " has been saved.";
      result = false;
    } else {
      hash.insert(std::to_string(id));
      result = this->save_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
    }
  }
  return result;
}

bool FileManager::delete_id_file(uint8_t id)
{
  bool result = false;
  std::unique_lock<std::shared_mutex> lock(this->mutex_);
  std::unordered_set<std::string> hash;
  result = load_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
  if (result) {
    if (id == 0) {
      for (const auto & element : hash) {
        LOG(INFO) << "delete id file: " << element;
      }
      hash.clear();
      result = save_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
    } else if (hash.find(std::to_string(id)) == hash.end()) {
      LOG(WARNING) << "id file: " << (int)id << " is not found.";
      result = false;
    } else {
      hash.erase(std::to_string(id));
      result = save_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
    }
  }

  return result;
}

bool FileManager::check_id_file(uint8_t id, std::vector<uint8_t> & valid_ids)
{
  bool result = false;
  std::shared_lock<std::shared_mutex> lock(this->mutex_);
  std::unordered_set<std::string> hash;
  result = load_sequence_data_(this->hash_file_path, this->hash_file_name, hash);
  if (result) {
    if (id == 0) {
      valid_ids.clear();
      for (const auto & id : hash) {
        valid_ids.push_back((std::stoi(id)));
      }
      std::sort(valid_ids.begin(), valid_ids.end());
    } else {
      if (hash.find(std::to_string(id)) != hash.end()) {
        valid_ids = { id };
      } else {
        valid_ids = {};
      }
    }
  }

  return result;
}

std::string FileManager::get_file_path(const std::string & file_suffix, uint8_t id)
{
  return this->folder_path + std::to_string(id) + "_" + file_suffix;
}
}  // namespace arm_manager
}  // namespace qrb