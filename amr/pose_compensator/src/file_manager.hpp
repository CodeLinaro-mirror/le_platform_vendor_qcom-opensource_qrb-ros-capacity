/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#ifndef FILE_MANAGER_HPP_
#define FILE_MANAGER_HPP_
#include<iostream>
#include<fstream>
#include<dirent.h>
#include<vector>
#include<cmath>
#include<algorithm>
class FileManager
{
private:
    /* data */
    std::string file_path_;
    std::string point_cloud_suffix_;
    std::string arm_pose_suffix_;
    void find_filenames_with_extension(const std::string& extension, std::vector<std::string>& filenames);
    bool find_filenames_with_name(const std::string& name);
    std::vector<int> get_ids_from_names(std::vector<std::string>& filenames);
    int get_id_from_string(const std::string& name);
public:
    bool check_station_exsist(int station_id);
    std::vector<int> get_all_record_station();
    bool delete_station_info(int station_id);
    FileManager(/* args */);
    ~FileManager();
};

#endif
























