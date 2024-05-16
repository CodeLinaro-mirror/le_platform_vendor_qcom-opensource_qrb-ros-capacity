/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */
#include"file_manager.hpp"

FileManager::FileManager(/* args */)
{
    file_path_ ="./";
    point_cloud_suffix_ = "pcd";
    arm_pose_suffix_ = "xml";
}

FileManager::~FileManager()
{
}
void FileManager::find_filenames_with_extension(const std::string& extension, std::vector<std::string>& filenames)
{

    struct dirent *ptr;
    DIR *dir;
    dir=opendir(file_path_.c_str());
    std::vector<std::string> all_files;
    while((ptr=readdir(dir))!=NULL){ // readdir can return next file entry point
    
        if(ptr->d_name[0] == '.')
            continue;
        all_files.push_back(ptr->d_name);
    }
    closedir(dir);
    for(int i=0;i<all_files.size();++i){
        std::string current_file = all_files[i];
        if(current_file.substr(current_file.find_last_of(".")+1)==extension){
            filenames.push_back(current_file);
        }
    }

}
bool FileManager::find_filenames_with_name(const std::string& name)
{
    struct dirent *ptr;
    DIR *dir;
    dir=opendir(file_path_.c_str());
    while((ptr=readdir(dir))!=NULL){ // readdir can return next file entry point
    
        if(ptr->d_name[0] == '.')
            continue;
        if(ptr->d_name == name){
            closedir(dir);
            return true;
        }
    }
    closedir(dir);
    return false;
}
bool FileManager::check_station_exsist(int station_id)
{
    std::string point_cloud_name = "point_cloud"+std::to_string(station_id)+"."+point_cloud_suffix_;
    std::string arm_pose_name = "arm_pose"+std::to_string(station_id)+"."+arm_pose_suffix_;
    if(find_filenames_with_name(point_cloud_name)&&find_filenames_with_name(arm_pose_name)){
        return true;
    }else{
        return false;
    }
}
int FileManager::get_id_from_string(const std::string& name)
{
    int order=0;
    int result = 0;
    int start_pos = name.find_last_of(".");
    for(int i=start_pos-1;i>0;i--){
        if(name[i]>'0' && name[i]<='9'){
            char num = name[i];
            result+=std::atoi(&num)*std::pow(10,order);
            order++;
        }else{
            break;
        }
    }
    return result;
}
std::vector<int> FileManager::get_ids_from_names(std::vector<std::string>& filenames)
{
    std::vector<int> ids;
    for(int i=0;i<filenames.size();++i){
        int id = get_id_from_string(filenames[i]);
        ids.push_back(id);
    }
    return ids;
}



std::vector<int> FileManager::get_all_record_station()
{
    std::vector<int> result;
    
    std::vector<int> pcd_ids;
    std::vector<int> pose_ids;
    std::vector<std::string> pcd_files;
    std::vector<std::string> xml_files;
    find_filenames_with_extension(arm_pose_suffix_,xml_files);
    find_filenames_with_extension(point_cloud_suffix_,pcd_files);
    pcd_ids=get_ids_from_names(pcd_files);
    pose_ids=get_ids_from_names(xml_files);
    std::sort(pcd_ids.begin(),pcd_ids.end());
    std::sort(pose_ids.begin(),pose_ids.end());
    std::set_intersection(pcd_ids.begin(),pcd_ids.end(),pose_ids.begin(),pose_ids.end(),std::back_inserter(result));
    return result;

}
bool FileManager::delete_station_info(int station_id)
{
    std::string full_pdc_file_name = file_path_ + "point_cloud" + std::to_string(station_id) +"." + point_cloud_suffix_ ;
    std::string full_xml_file_name = file_path_ + "arm_pose" + std::to_string(station_id) +"." + arm_pose_suffix_ ;
    int result1 = std::remove(full_pdc_file_name.c_str());
    int result2 = std::remove(full_xml_file_name.c_str());
    if(result1 == 0 && result2 == 0){
        return true;
    }else{
        return false;
    }
}
