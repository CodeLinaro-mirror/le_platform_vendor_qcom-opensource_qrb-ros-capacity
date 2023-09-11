/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef STORAGE_HELPER_HPP_
#define STORAGE_HELPER_HPP_


#include <map>

#include "marking_system/narrow_info.hpp"

namespace navigator
{
class StorageHelper
{
public:
  StorageHelper(std::string save_file_path, std::string backup_file_path);
  ~StorageHelper();

  bool save(std::map<uint8_t, narrow_info>& narrow_info_list);
  bool load(std::map<uint8_t, narrow_info>& narrow_info_list);

private:
  bool backup();

  inline bool path_exits(std::string path);
  bool create_parent_dir(std::string file_path);

  void createXMLDocument();
  bool parseXMLDocument();

  std::string save_file_path_;
  std::string backup_file_path_;
};

}  // namespace navigator

#endif  // STORAGE_HELPER_HPP_