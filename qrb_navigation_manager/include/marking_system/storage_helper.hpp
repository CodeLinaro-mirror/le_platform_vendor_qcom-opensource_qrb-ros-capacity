/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef STORAGE_HELPER_HPP_
#define STORAGE_HELPER_HPP_

#include <tinyxml2.h>

#include <map>

#include "marking_system/narrow_info.hpp"
#include "rclcpp/rclcpp.hpp"

namespace qrb
{
namespace navigation_manager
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

  void createXMLDocument(tinyxml2::XMLDocument& doc,
                         std::map<uint8_t, narrow_info>& narrow_info_list);
  bool parseXMLDocument(tinyxml2::XMLDocument& doc,
                        std::map<uint8_t, narrow_info>& narrow_info_list);

  std::string save_file_path_;
  std::string backup_file_path_;
  rclcpp::Logger logger_{ rclcpp::get_logger("storage_helper") };
};

}  // namespace navigation_manager
}  // namespace qrb
#endif  // STORAGE_HELPER_HPP_