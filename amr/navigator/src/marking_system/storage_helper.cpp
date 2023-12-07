/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "marking_system/storage_helper.hpp"

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>

namespace navigator
{
StorageHelper::StorageHelper(std::string save_file_path, std::string backup_file_path)
  : save_file_path_(save_file_path)
  , backup_file_path_(backup_file_path))
{
}

StorageHelper::~StorageHelper()
{
}

bool StorageHelper::save(std::map<uint8_t, narrow_info>& narrow_info_list)
{
  return true;
}

bool StorageHelper::load(std::map<uint8_t, narrow_info>& narrow_info_list)
{
  return true;
}

bool StorageHelper::backup()
{
  return true;
}

bool StorageHelper::path_exits(std::string path)
{
  return access(path.c_str(), F_OK) == 0;
}

bool StorageHelper::create_parent_dir(std::string file_path)
{
  return true;
}

void StorageHelper::createXMLDocument()
{
}

bool StorageHelper::parseXMLDocument()
{
  return true;
}

}  // namespace navigator