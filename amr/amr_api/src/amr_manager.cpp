/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <string.h>
#include <pthread.h>
#include "amr_callback_base.hpp"
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <utility>
#include <float.h>
#include <iostream>
#include <fstream>

namespace amr_api
{
static std::map<uint64_t, string> socket_return_value_;
static motion_pose_changed_func_t motion_pose_changed_callback_;
static command_status_completed_func_t cmd_status_completed_callback_;
static amr_state_changed_func_t amr_state_changed_callback_;

AMRManager* AMRManager::m_AMRManager = new (std::nothrow) AMRManager();

AMRManager::AMRManager()
{
  std::unique_lock<std::mutex> lk(request_mutex_);
  printf("[amr_manager]:init_socket\n");
  init_socket();
  init_socket_daemon();
}

AMRManager::~AMRManager()
{
  release_socket();
}

AMRManager* AMRManager::get_instance()
{
  //printf("[amr_manager]:get_instance\n");
  return m_AMRManager;
}

bool AMRManager::init_amr()
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:init_amr\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::InitAMR;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Initialize AMR failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(msg, api_result);
  if (!res) {
    printf("[amr_manager]:Initialize AMR failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }
  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Initialize AMR successfully\n");
    print_api_duration(api_id, start);
    return true;
  } else if (api_result == (int8_t)ApiResult::FAIL) {
    printf("[amr_manager]:Initialize AMR failed\n");
    print_api_duration(api_id, start);
    return false;
  }
  printf("[amr_manager]:Initialize AMR failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::release_amr()
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:release_amr\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::ReleaseAMR;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Release AMR failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(msg, api_result);
  if (!res) {
    printf("[amr_manager]:Send command failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }
  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Release AMR successfully\n");
    print_api_duration(api_id, start);
    return true;
  } else if (api_result == (int8_t)ApiResult::FAIL) {
    printf("[amr_manager]:Release AMR failed\n");
    print_api_duration(api_id, start);
    return false;
  }
  printf("[amr_manager]:Release AMR failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

CmdStatus AMRManager::send_cmd(Command cmd, double* buf, int len)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:send_cmd\n");

  if (((cmd == Command::P2PNav) || (cmd == Command::FollowPath))
     && (buf == nullptr)) {
    printf("[amr_manager]:Send command failed, goal is null\n");
    return CmdStatus::CMD_INVALID;
  }

  if (((cmd == Command::P2PNav) && (len != 3)) ||
      ((cmd == Command::FollowPath) && (len < 3))) {
    printf("[amr_manager]:Send command failed, goal size(%d) is invalid\n", len);
    return CmdStatus::CMD_INVALID;
  }

  vector<amr_pose> goal;
  printf("[amr_manager]:send cmd, buf len = %d\n", len);
  for (int i = 0; i < len; i += 3) {
    amr_pose pose;
    pose.x = buf[i];
    pose.y = buf[i + 1];
    pose.angle = buf[i + 2];
    goal.push_back(pose);
  }

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::SendCmd;
  call_cmd_api(api_request_id, api_id, cmd, goal);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Send command failed due to no return value\n");
    print_api_duration(api_id, start);
    return CmdStatus::FAILED;
  }

  int8_t api_result;
  res = convert_str_to_integer(msg, api_result);
  if (!res) {
    printf("[amr_manager]:Send command failed due to no return value\n");
    print_api_duration(api_id, start);
    return CmdStatus::FAILED;
  }
  if (api_result > (int8_t)CmdStatus::STATE_INVALID) {
    printf("[amr_manager]:Send command failed, error code = %d\n", api_result);
    print_api_duration(api_id, start);
    return CmdStatus::FAILED;
  }
  printf("[amr_manager]:Send command, result is %s\n", StringUtil::cmd_status_to_string(api_result).c_str());
  print_api_duration(api_id, start);
  return (CmdStatus)api_result;
}

CmdStatus AMRManager::send_subcmd(SubCommand cmd)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:send_subcmd\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::SendSubCmd;
  call_subcmd_api(api_request_id, api_id, cmd);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Send sub command failed due to no return value\n");
    print_api_duration(api_id, start);
    return CmdStatus::FAILED;
  }

  int8_t api_result;
  res = convert_str_to_integer(msg, api_result);
  if (!res) {
    printf("[amr_manager]:Send sub command failed due to no return value\n");
    print_api_duration(api_id, start);
    return CmdStatus::FAILED;
  }
  if (api_result > (int8_t)CmdStatus::STATE_INVALID) {
    printf("[amr_manager]:Send sub command failed, error code = %d\n", api_result);
    print_api_duration(api_id, start);
    return CmdStatus::FAILED;
  }
  printf("[amr_manager]:Send sub command, result is %s\n", StringUtil::cmd_status_to_string(api_result).c_str());
  print_api_duration(api_id, start);
  return (CmdStatus)api_result;
}

bool AMRManager::me_completed()
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:me_completed\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::ME_Completed;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Send sub command failed due to no  return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Send ME completed failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:ME completed successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:ME completed failed\n");
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::get_map(grid_map& map)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:get_map\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetMap;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Get map failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }
  res = set_map(msg, map);
  if (!res) {
    printf("[amr_manager]:Get map failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  printf("[amr_manager]:Get map successfully\n");
  print_api_duration(api_id, start);
  return true;
}

void AMRManager:: save_map(grid_map& map)
{
  uint32_t map_x_size = map.width;
  uint32_t map_y_size = map.height;
  int8_t* data_ptr = map.data;
  float map_resolution = map.resolution;
  const char* file = "save_map.txt";
  if (remove(file) != 0) {
    printf("[amr_manager]:Delete file failed");
  } else {
    printf("[amr_manager]:Delete file successfully");
  }

  std::ofstream ofs;
  ofs.open("save_map.txt", ios::out);
  if(!ofs.is_open()) {
    return;
  }
  std::string x_str = std::to_string(map_x_size);
  std::string y_str = std::to_string(map_y_size);
  std::string r_str = std::to_string(map_resolution);
  std::string data_str = "";
  uint32_t size = map_x_size * map_y_size;
  std::string s_str = std::to_string(size);
  ofs << x_str << endl;
  ofs << y_str << endl;
  ofs << r_str << endl;
  ofs << s_str << endl;
  for (uint32_t i = 0; i < size; i++) {
    int8_t map_data = data_ptr[i];
    data_str.append(std::to_string(map_data));
    if (i != (size - 1)) {
      data_str.append(",");
    }
    if ((i != 0) && (i % map_x_size) == 0 ) {
      ofs << data_str << endl;
      data_str = "";
    }
   }
  ofs.close();
}

bool AMRManager::get_amr_pose(amr_pose& pose)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:get_amr_pose\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetAMRPose;

  call_amr_pose_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Get pose failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  res = set_amr_pose(msg, pose);
  if (!res) {
    printf("[amr_manager]:Get pose failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  printf("[amr_manager]:Get pose successfully\n");
  print_api_duration(api_id, start);
  return true;
}

bool AMRManager::get_amr_status(status_info& info)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:get_amr_status\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetAMRStatus;
  call_amr_status_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  int8_t res = get_string_return_value(api_request_id, msg);
  if (res == (int8_t)ApiResult::FAIL) {
    printf("[amr_manager]:Get amr status failed\n");
    print_api_duration(api_id, start);
    return false;
  }

  res = set_amr_status_info(msg, info);
  if (!res) {
    printf("[amr_manager]:Get amr status failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  printf("[amr_manager]:Get amr status information successfully\n");
  print_api_duration(api_id, start);
  return true;
}

void AMRManager::register_amr_state_cb(amr_state_changed_func_t f)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:register_amr_state_cb\n");

  if (nullptr == f) {
    printf("[amr_manager]:Register AMR status callback failed because callback is null\n");
    return;
  }

  amr_state_changed_callback_ = f;

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RegisterAMRStateCB;
  call_void_api(api_request_id, api_id);

  printf("[amr_manager]:Register AMR status callback successfully\n");
  print_api_duration(api_id, start);
}

void AMRManager::register_amr_motion_path_cb(motion_pose_changed_func_t f)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:register_amr_motion_path_cb\n");

  if (nullptr == f) {
    printf("[amr_manager]:Register AMR motion path callback failed because callback is null\n");
    return;
  }

  motion_pose_changed_callback_ = f;

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RegisterAMRMotionPathCB;
  call_void_api(api_request_id, api_id);

  printf("[amr_manager]:Register AMR motion path callback successfully\n");
  print_api_duration(api_id, start);
}

void AMRManager::register_command_status_cb(command_status_completed_func_t f)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:register_command_status_cb\n");

  if (nullptr == f) {
    printf("[amr_manager]:Register command status callback failed because callback is null\n");
    return;
  }

  cmd_status_completed_callback_ = f;

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RegisterCommandStatusCB;
  call_void_api(api_request_id, api_id);

  printf("[amr_manager]:Register command status callback successfully\n");
  print_api_duration(api_id, start);
}

void AMRManager::set_developer_mode(bool enable)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::EnableDeveloperMode;
  call_develop_mode_api(api_request_id, api_id, enable);

  printf("[amr_manager]:Set developer mode: %d\n", enable ? 1 : 0);
  print_api_duration(api_id, start);
}

int8_t AMRManager::add_marked_narrow_area(narrow_area* area)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  if (area == nullptr) {
    printf("[amr_manager]:Add narrow area failed because area is nullptr\n");
    return 0;
  }
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AddMarkedNarrowArea;
  call_add_marked_narrow_area_api(api_request_id, api_id, area);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Add narrow area failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Add narrow area failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Add narrow area, result is %d\n", api_result);
  print_api_duration(api_id, start);
  return api_result;
}

int8_t AMRManager::add_marked_point(amr_pose* point)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  if (point == nullptr) {
    printf("[amr_manager]:Add marked point failed because point is nullptr\n");
    return 0;
  }
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AddMarkedPoint;
  call_add_marked_point_api(api_request_id, api_id, point);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Add marked point failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Add marked point failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Add marked point, result is %d\n", api_result);
  print_api_duration(api_id, start);
  return api_result;
}

uint8_t AMRManager::get_marked_narrow_area_list(narrow_area* list)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetMarkedNarrowAreaList;
  call_get_marked_narrow_area_id_list_api(api_request_id, api_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get narrow area list failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  uint8_t count;
  res = set_narrow_area_list(api_result_str, list, count);
  if (!res) {
    printf("[amr_manager]:Get narrow area list failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Get narrow area list(size = %d) successfully\n", count);
  print_api_duration(api_id, start);
  return count;
}

bool AMRManager::get_marked_point_list(uint32_t narrow_area_id, amr_pose* list)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetMarkedPointList;
  call_get_marked_point_list_api(api_request_id, api_id, narrow_area_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get marked point list failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  res = set_marked_point_list(api_result_str, list);
  if (!res) {
    printf("[amr_manager]:Get marked point list failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  printf("[amr_manager]:Get marked point list successfully\n");
  print_api_duration(api_id, start);
  return true;
}

bool AMRManager::delete_marked_narrow_area(uint32_t id)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::DeleteMarkedNarrowArea;
  call_delete_marked_narrow_area_api(api_request_id, api_id, id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Delete narrow area failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Delete narrow area failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Delete narrow area successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Delete narrow area failed\n");
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::delete_marked_point(amr_pose& point)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::DeleteMarkedPoint;
  call_delete_marked_point_api(api_request_id, api_id, point);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Delete marked point failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Delete marked point failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Delete marked point successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Delete marked point failed\n");
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::change_mode(uint8_t mode)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::ChangeMode;
  call_change_mode_api(api_request_id, api_id, mode);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Change mode failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Change mode failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Change mode successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Change mode failed\n");
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::adjust_angle(double angle)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AdjustAngle;
  call_adjust_angle_api(api_request_id, api_id, angle);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Adjust angle failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Adjust angle failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Adjust angle successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Adjust angle failed\n");
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::adjust_linear_odom(double odom)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AdjustLinearOdom;
  call_adjust_linear_odom_api(api_request_id, api_id, odom);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Adjust linear odom failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Adjust linear odom failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Adjust linear odom successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Adjust linear odom failed\n");
  print_api_duration(api_id, start);
  return false;
}

uint32_t AMRManager::add_waypoint(amr_pose& point)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  if (is_waypoint_invalid(point)) {
    printf("[amr_manager]:Add waypoint failed due to invalid waypoint\n");
    return 0;
  }

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AddWaypoint;
  call_add_waypoint_api(api_request_id, api_id, point);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Add waypoint failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  uint32_t api_result;
  res = convert_str_to_integer32(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Add waypoint failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Add waypoint, waypoint id = %d\n", api_result);
  print_api_duration(api_id, start);
  return api_result;
}

bool AMRManager::remove_waypoint(amr_pose& waypoint)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:Remove waypoint(%f,%f,%f)\n", waypoint.x, waypoint.y, waypoint.angle);
  uint32_t list[255];
  uint32_t len = get_waypoint_id_list(list);
  amr_pose point;
  uint32_t waypoint_id = 0;
  for (uint32_t i = 0; i < len; i++) {
    bool result = get_waypoint(list[i], point);
    if (!result) {
      printf("[amr_manager]:Get waypoint(%d) failed\n", list[i]);
      continue;
    }
    //printf("[amr_manager]:Check waypoint(%lf,%lf,%lf) id = %d\n", point.x, point.y, point.angle, list[i]);
    if ((point.x == waypoint.x) && (point.y == waypoint.y)) {
        waypoint_id = list[i];
        printf("[amr_manager]:Remove waypoint id = %d\n", waypoint_id);
        break;
    }
  }
  bool res = remove_waypoint(waypoint_id);
  print_api_duration((uint8_t)APIID::RemoveWaypoint, start);
  return res;
}

bool AMRManager::remove_waypoint(uint32_t id)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RemoveWaypoint;
  call_remove_waypoint_api(api_request_id, api_id, id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Remove waypoint failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Remove waypoint failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Remove waypoint successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Remove waypoint failed\n");
  print_api_duration(api_id, start);
  return false;
}

uint32_t AMRManager::get_waypoint_id_list(uint32_t* list)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetWaypointIDList;
  call_get_waypoint_id_list_api(api_request_id, api_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get waypoint id list failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  uint32_t count;
  res = set_waypoint_id_list(api_result_str, list, count);
  if (!res) {
    printf("[amr_manager]:Get waypoint id list failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Get waypoint id list(count = %d) successfully\n", count);
  print_api_duration(api_id, start);
  return count;
}

bool AMRManager::get_waypoint(uint32_t id, amr_pose& point)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetWaypoint;
  call_get_waypoint_api(api_request_id, api_id, id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get waypoint failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  res = set_waypoint(api_result_str, point);
  if (!res) {
    printf("[amr_manager]:Get waypoint failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  printf("[amr_manager]:Get waypoint successfully\n");
  print_api_duration(api_id, start);
  return true;
}

bool AMRManager::add_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  vector<uint32_t> path;
  path.push_back(waypoint_id);
  printf("[amr_manager]:Add virtual path, buf len = %d\n", len);
  for (uint32_t i = 0; i < len; i++) {
    path.push_back(buf[i]);
  }

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AddVirtualPath;
  call_add_virtual_path_api(api_request_id, api_id, path);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Add virtual path failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Add virtual path because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Add virtual path successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Add virtual path failed\n");
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::remove_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  vector<uint32_t> path;
  path.push_back(waypoint_id);
  printf("[amr_manager]:Remove virtual path, buf len = %d\n", len);
  for (uint32_t i = 0; i < len; i++) {
    path.push_back(buf[i]);
  }

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RemoveVirtualPath;
  call_remove_virtual_path_api(api_request_id, api_id, path);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Remove virtual path failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Remove virtual path because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Remove virtual path successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Remove virtual path failed\n");
  print_api_duration(api_id, start);
  return false;
}

uint32_t AMRManager::get_virtual_path(uint32_t waypoint_id, uint32_t* buf)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetVirtualPath;
  call_get_virtual_path_api(api_request_id, api_id, waypoint_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get virtual path failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  uint32_t count;
  res = set_virtual_path(api_result_str, buf, count);
  if (!res) {
    printf("[amr_manager]:Get virtual path failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Get virtual path(count = %d) successfully\n", count);
  print_api_duration(api_id, start);
  return count;
}

uint32_t AMRManager::add_target_waypoint(amr_pose& point)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::AddTargetWaypoint;
  call_add_waypoint_api(api_request_id, api_id, point);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Add target waypoint failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  uint32_t api_result;
  res = convert_str_to_integer32(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Add target waypoint failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Add waypoint, waypoint id = %d\n", api_result);
  print_api_duration(api_id, start);
  return api_result;
}

bool AMRManager::record_compensated_position(uint32_t id)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RecordCompensatedPosition;
  call_record_compensated_position_api(api_request_id, api_id, id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Record compensated position failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Record compensated position because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Record compensated position successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Record compensated position failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::remove_compensated_position(uint32_t id)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::RemoveCompensatedPosition;
  call_remove_compensated_position_api(api_request_id, api_id, id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Remove compensated position failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Remove compensated position because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Remove compensated position successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Remove compensated position failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

uint32_t AMRManager::get_compensated_position_list(uint32_t* list)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetCompensatedPositionList;
  call_get_waypoint_id_list_api(api_request_id, api_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get compensated position list failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  uint32_t count;
  res = set_compensated_position_list(api_result_str, list, count);
  if (!res) {
    printf("[amr_manager]:Get compensated position list failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Get compensated position list(count = %d) successfully\n", count);
  print_api_duration(api_id, start);
  return count;
}

bool AMRManager::compensate_position(uint32_t id)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::CompensatePosition;
  call_compensate_position_api(api_request_id, api_id, id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Compensate position failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Compensate position because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Compensate position successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Compensate position failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

ARMMode AMRManager::get_arm_mode()
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  printf("[amr_manager]:get_arm_mode\n");

  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetARMMode;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Get ARM mode failed due to no return value\n");
    print_api_duration(api_id, start);
    return ARMMode::UNKNOWN;
  }

  int8_t api_result;
  res = convert_str_to_integer(msg, api_result);
  if (!res) {
    printf("[amr_manager]:Get ARM mode failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return ARMMode::UNKNOWN;
  }
  if (api_result < 0) {
    printf("[amr_manager]:Get ARM mode failed because return value is negative\n");
    print_api_duration(api_id, start);
    return ARMMode::UNKNOWN;
  }

  printf("[amr_manager]:Get ARM mode successfully, mode = %d\n", api_result);
  print_api_duration(api_id, start);
  return (ARMMode)api_result;
}

bool AMRManager::set_arm_mode(ARMMode mode)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::SetARMMode;
  call_set_arm_mode_api(api_request_id, api_id, (uint8_t)mode);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Set ARM mode failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Set ARM mode failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Set ARM mode successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Set ARM mode failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::move_arm_tcp_pose(double x, double y, double z, double rx, double ry, double rz)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::MoveARMTcpPose;
  call_arm_tcp_pose_api(api_request_id, api_id, x, y, z, rx, ry, rz);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Move ARM tcp pose failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Move ARM tcp pose failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Move ARM tcp pose successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Move ARM tcp pose failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

uint32_t AMRManager::get_arm_tcp_pose(double* pose)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetARMTcpPose;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Get ARM tcp pose failed due to no return value\n");
    print_api_duration(api_id, start);
    return 0;
  }

  uint32_t size;
  res = set_arm_tcp_pose(api_result_str, pose, size);
  if (!res) {
    printf("[amr_manager]:Get ARM tcp pose failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return 0;
  }

  printf("[amr_manager]:Get ARM tcp pose(size = %d) successfully\n", size);
  print_api_duration(api_id, start);
  return size;
}

bool AMRManager::arm_target_reachable(double x, double y, double z, double rx, double ry, double rz)
{
  chrono::steady_clock::time_point start = chrono::steady_clock::now();
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::ARMTargetReachable;
  call_arm_tcp_pose_api(api_request_id, api_id, x, y, z, rx, ry, rz);

  wait(api_request_id);

  string api_result_str;
  bool res = get_string_return_value(api_request_id, api_result_str);
  if (!res) {
    printf("[amr_manager]:Confirm arm target reachable failed due to no return value\n");
    print_api_duration(api_id, start);
    return false;
  }

  int8_t api_result;
  res = convert_str_to_integer(api_result_str, api_result);
  if (!res) {
    printf("[amr_manager]:Confirm arm target reachable failed because return value is invalid\n");
    print_api_duration(api_id, start);
    return false;
  }

  if (api_result == (int8_t)ApiResult::SUCCESS) {
    printf("[amr_manager]:Confirm arm target reachable successfully\n");
    print_api_duration(api_id, start);
    return true;
  }
  printf("[amr_manager]:Confirm arm target reachable failed, error code = %d\n", api_result);
  print_api_duration(api_id, start);
  return false;
}

bool AMRManager::init_socket()
{
  int ret = 0;
  unlink(CLIENT_SOCKET_PATH);
  // create socket
  socket_client_fd_ = socket(AF_LOCAL, SOCK_STREAM, 0);
  if (socket_client_fd_ < 0) {
    printf("[amr_manager]:Create socket client failed\n");
    return false;
  }

  // bind client
  struct sockaddr_un client_addr;
  client_addr.sun_family = AF_LOCAL;
  snprintf(client_addr.sun_path, strlen(CLIENT_SOCKET_PATH) + 1, CLIENT_SOCKET_PATH);
  ret = bind(socket_client_fd_, (struct sockaddr *)&client_addr, sizeof(client_addr));
  if (ret < 0) {
    printf("[amr_manager]:Bind socket(%s) failed\n", CLIENT_SOCKET_PATH);
    return false;
  }

  // connect server
  struct sockaddr_un server_addr;
  server_addr.sun_family = AF_LOCAL;
  snprintf(server_addr.sun_path, strlen(SERVER_SOCKET_PATH) + 1, SERVER_SOCKET_PATH);
  ret = connect(socket_client_fd_, (struct sockaddr *)&server_addr, sizeof(server_addr));
  if (ret < 0) {
    printf("[amr_manager]:Connect socket(%s) failed\n", SERVER_SOCKET_PATH);
    return false;
  }
  socket_ready_ = true;
  socket_disconnection_ = false;

  // create receive thread
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "socket_msg");
    receive_socket_msg();
  };
  thread_ = std::make_shared<std::thread>(fun);
  printf("[amr_manager]:Initialize socket(%s) successfully\n", CLIENT_SOCKET_PATH);
  return true;
}

void AMRManager::release_socket()
{
  close(socket_client_fd_);
  socket_ready_ = false;
  if (thread_ && thread_->joinable()) {
    thread_->detach();
    thread_ = nullptr;
  }
  printf("[amr_manager]:Release socket(%s) successfully\n", CLIENT_SOCKET_PATH);
}

void AMRManager::init_socket_daemon()
{
  // create daemon thread
  auto fun = [this]() -> void {
    pthread_setname_np(pthread_self(), "socket_daemon");
    reinitialize_socket();
  };
  daemon_thread_ = std::make_shared<std::thread>(fun);
  printf("[amr_manager]:Initialize socket daemon thread successfully\n");
}

void AMRManager::reinitialize_socket()
{
  while(1) {
    if(socket_disconnection_) {
      release_socket();
      bool res;
      uint32_t count = 0;
      do {
        if (count > 30) {
          break;
        }

        uint32_t duration = 1000 * 1000;//1s
        if (count < 10) {
          duration *= 2;
        } else if (count < 20) {
          duration *= 5;
        } else {
          duration *= 10;
        }
        usleep(duration);
        printf("[amr_manager]:Reinitialize socket...\n");
        res = init_socket();
        count++;
      } while (!res);
    }
    wait();
  }
}

void AMRManager::wait()
{
  std::unique_lock<std::mutex> lck(socket_mtx_);
  cv_.wait(lck);
}

void AMRManager::notify_socket_reinitialize()
{
  socket_disconnection_ = true;
  cv_.notify_one();
}

void AMRManager::send_socket_msg(uint64_t id, char* msg_body)
{
  char buf[SOCKET_MSG_SIZE_MAX + 1];
  uint32_t msg_body_len = strlen(msg_body);

  if ((nullptr == msg_body) || (msg_body_len == 0)) {
    printf("[amr_manager]:Socket msg is invalid\n");
    return;
  }

  //printf("[amr_manager]:Socket msg_body_len:%u\n", msg_body_len);
  // send_message = MSG_ID + MSG_SEPARATOR + msg_body_len + MSG_SEPARATOR + msg_body
  std::string msg_separator = SOCKET_MSG_SEPARATOR;
  std::string msg_header = "";
  msg_header.append(std::to_string(id));
  msg_header.append(msg_separator);
  msg_header.append(std::to_string(msg_body_len));
  msg_header.append(msg_separator);
  uint32_t msg_header_len = msg_header.size();
  uint64_t socket_msg_body_size_max = SOCKET_MSG_SIZE_MAX - msg_header_len;

  if (msg_body_len <= socket_msg_body_size_max) {
    memset(buf, 0x00, SOCKET_MSG_SIZE_MAX + 1);//add end char
    memcpy(buf, (const char*)msg_header.c_str(), msg_header_len);
    memcpy(buf + msg_header_len, msg_body, msg_body_len);
    uint32_t msg_len = strlen(buf);
    int sent_len = send(socket_client_fd_, buf, msg_len, 0);
    if (sent_len < 0) {
      printf("[amr_manager]:Send socket msg failed, sent_len = %d, error code = %s\n",
              sent_len, strerror(errno));
      return;
    }
    printf("[amr_manager]:Send socket msg successful, header_len = %d, body_len = %d, sent_len = %d\n",
              msg_header_len, msg_body_len, sent_len);
    return;
  } else {
    uint32_t total_sent_body_len = 0;
    while(1) {
      memset(buf, 0x00, SOCKET_MSG_SIZE_MAX + 1);//add end char
      uint32_t unsend_body_len = msg_body_len - total_sent_body_len;
      uint32_t send_body_len = 0;
      if (unsend_body_len > socket_msg_body_size_max) {
        send_body_len = socket_msg_body_size_max;
      } else {
        send_body_len = unsend_body_len;
      }
      printf("[amr_manager]:to_send_body_len:%u, unsend_body_len = %u, total_sent_body_len = %u\n",
            send_body_len, unsend_body_len, total_sent_body_len);
      memcpy(buf, (const char*)msg_header.c_str(), msg_header_len);
      memcpy(buf + msg_header_len, msg_body + total_sent_body_len, send_body_len);

      uint32_t send_len = msg_header_len + send_body_len;

      int res = send(socket_client_fd_, buf, send_len, 0);
      if (res < 0) {
        printf("[amr_manager]:Send socket msg failed, error code = %d\n", res);
        return;
      }
      printf("[amr_manager]:Send socket msg, header_len = %d, body_len = %d, total_body_len = %d\n",
            msg_header_len, send_body_len, msg_body_len);

      total_sent_body_len += send_body_len;
      if (total_sent_body_len == msg_body_len) {
        break;
      } else if (total_sent_body_len > msg_body_len) {
        printf("[amr_manager]:Send socket msg failed, msg_body_len = %u, total_sent_body_len = %u\n",
                  msg_body_len, total_sent_body_len);
        return;
      }
    }
    printf("[amr_manager]:Send socket msg body(len = %d) successfully\n", total_sent_body_len);
  }
}

void AMRManager::receive_socket_msg()
{
  char buf[SOCKET_MSG_SIZE_MAX];
  uint64_t long_msg_body_total_len;
  uint64_t received_long_msg_body_total_len;
  bool receiving_long_msg = false;
  string long_msg_body_str;
  uint64_t long_msg_id;

  while(socket_ready_) {
    // recevie socket message
    // essage = MSG_ID + MSG_SEPARATOR + msg_body_len + MSG_SEPARATOR +  msg_body
    memset(buf, 0x00, sizeof(buf));
    int recv_len = recv(socket_client_fd_, buf, sizeof(buf), 0);
    if (recv_len <= 0) {
      printf("[amr_manager]:Socket maybe disconnect, error code = %d\n", recv_len);
      notify_socket_reinitialize();
      return;
    }
    if (recv_len < SOCKET_MSG_SIZE_MAX) {
      printf("[amr_manager]:Receive socket message, len = %d\n", recv_len);
    }

    string msg_separator = SOCKET_MSG_SEPARATOR;
    string msg_id_str = "";
    string msg_len_str = "";
    string msg_body_str = "";
    int separator_count = SOCKET_MSG_SEPARATOR_ID_INDEX;
    for(int i = 0; i < recv_len; i++) {
      char tmp = buf[i];
      if (separator_count == 0) {
        //parse msg id
        if (tmp != *(msg_separator.c_str())) {
          msg_id_str.append(1, tmp);
        } else {
          separator_count = SOCKET_MSG_SEPARATOR_LENGTH_INDEX;
        }
      } else if (separator_count == 1) {
        //parse msg length
        if (tmp != *(msg_separator.c_str())) {
          msg_len_str.append(1, tmp);
        } else {
          separator_count = SOCKET_MSG_SEPARATOR_BODY_INDEX;
        }
      } else if (separator_count == 2) {
          //parse msg body
        if (tmp != *(msg_separator.c_str())) {
          msg_body_str.append(1, tmp);
        }
      }
    }
    uint64_t msg_id = std::stoul(msg_id_str);
    uint32_t msg_body_len = std::stoi(msg_len_str);
    uint64_t received_msg_len = msg_body_str.size();

    //handle long message
    if ((received_msg_len < msg_body_len) && !receiving_long_msg) {
      receiving_long_msg = true;
      long_msg_body_total_len = msg_body_len;
      long_msg_id = msg_id;
      printf("[amr_manager]:Received long msg, total size = %ld, msg id = %ld\n",
            long_msg_body_total_len, long_msg_id);
    }

    if (receiving_long_msg && (msg_id == long_msg_id)) {
      received_long_msg_body_total_len += received_msg_len;
      long_msg_body_str.append(msg_body_str);
      if (received_long_msg_body_total_len < long_msg_body_total_len) {
        printf("[amr_manager]:Received long msg(%ld), total = %ld, total_received_len = %ld, continue...\n",
              received_msg_len, long_msg_body_total_len, received_long_msg_body_total_len);
        continue;
      } else {
        printf("[amr_manager]:Received long msg completed, total = %ld, total_received_len = %ld\n",
              long_msg_body_total_len, received_long_msg_body_total_len);
        parse_socket_msg_to_api(long_msg_id, long_msg_body_str);
        receiving_long_msg = false;
        long_msg_body_total_len = 0;
        received_long_msg_body_total_len = 0;
        long_msg_id = 0;
        long_msg_body_str = "";
        notify(msg_id);
        continue;
      }
    }

    parse_socket_msg_to_api(msg_id, msg_body_str);
    printf("[amr_manager]:Receive request id(%ld), len(%d)\n", msg_id, msg_body_len);
    notify(msg_id);
  }
  printf("[amr_manager]:Receive socket msg thread end...\n");
  close (socket_client_fd_);
}

void AMRManager::wait(uint64_t id)
{
  std::unique_lock<std::mutex> lck(mtx_);
  api_wait_id_ = id;
  printf("[amr_manager]:wait..., request id = %ld\n", api_wait_id_);
  cv_.wait(lck);
  printf("[amr_manager]:continue..., request id = %ld\n", api_wait_id_);
}

void AMRManager::notify(uint64_t id)
{
  std::unique_lock<std::mutex> lck(mtx_);
  if (id == api_wait_id_) {
    printf("[amr_manager]:notify, request id = %ld\n", id);
    cv_.notify_all();
  }
}

void AMRManager::parse_socket_msg_to_api(uint64_t api_request_id, string msg_body)
{
  if (msg_body.empty()) {
    printf("[amr_manager]:Socket msg is null\n");
    return;
  }

  uint16_t total_len = msg_body.length();
  uint8_t api_id = parse_api_id(msg_body);

  if (total_len < SOCKET_MSG_SIZE_MAX) {
    printf("[amr_manager]:Receive API request result, socket request id = %lu, API id = %s, len = %d\n",
       api_request_id, StringUtil::api_id_to_string(api_id).c_str(), total_len);
  }

  switch((APIID)api_id) {
    case APIID::InitAMR:
    case APIID::ReleaseAMR:
    case APIID::ME_Completed:
    case APIID::SendCmd:
    case APIID::SendSubCmd:
    case APIID::GetMap:
    case APIID::GetAMRPose:
    case APIID::GetAMRStatus:
    case APIID::AddMarkedNarrowArea:
    case APIID::AddMarkedPoint:
    case APIID::GetMarkedNarrowAreaList:
    case APIID::GetMarkedPointList:
    case APIID::DeleteMarkedNarrowArea:
    case APIID::DeleteMarkedPoint:
    case APIID::CheckAnchorPoint:
    case APIID::AddWaypoint:
    case APIID::RemoveWaypoint:
    case APIID::GetWaypointIDList:
    case APIID::GetWaypoint:
    case APIID::AddVirtualPath:
    case APIID::RemoveVirtualPath:
    case APIID::GetVirtualPath:
    case APIID::AddTargetWaypoint:
    case APIID::RecordCompensatedPosition:
    case APIID::CompensatePosition:
    case APIID::GetARMMode:
    case APIID::SetARMMode:
    case APIID::MoveARMTcpPose:
    case APIID::GetARMTcpPose:
    case APIID::ARMTargetReachable:
    {
      string api_return_value;
      bool res = parse_api_return_value(msg_body, api_return_value);
      if (res) {
        socket_return_value_.insert(pair<uint64_t, string>(api_request_id, api_return_value));
      }
      break;
    }
    case APIID::RegisterAMRMotionPathCB:
    {
      if (nullptr == motion_pose_changed_callback_) {
        printf("[amr_manager]:Motion pose changed callback is null\n");
        break;
      }
      string api_return_value;
      bool res = parse_api_return_value(msg_body, api_return_value);
      if (res) {
        amr_pose pose;
        set_amr_pose(api_return_value, pose);
        motion_pose_changed_callback_(pose);
      }
      break;
    }
    case APIID::RegisterCommandStatusCB:
    {
      if (nullptr == cmd_status_completed_callback_) {
        printf("[amr_manager]:Command status completed callback is null\n");
        break;
      }
      string api_return_value;
      bool res = parse_api_return_value(msg_body, api_return_value);
      if (res) {
        Command cmd;
        CmdStatus result;
        set_command_status(api_return_value, cmd, result);
        cmd_status_completed_callback_(cmd, result);
      }
      break;
    }
    case APIID::RegisterAMRStateCB:
    {
      if (nullptr == amr_state_changed_callback_) {
        printf("[amr_manager]:AMR status changed callback is null\n");
        break;
      }
      string api_return_value;
      bool res = parse_api_return_value(msg_body, api_return_value);
      if (res) {
        status_info info;
        set_amr_state_changed_info(api_return_value, info);
        amr_state_changed_callback_(info);
      }
      break;
    }
    default:
    {
      string api_id_str = convert_api_id_to_string(api_id);
      printf("[amr_manager]:Receive invalid API = %s, request id = %lu\n", api_id_str.c_str(), api_request_id);
      break;
    }
  }
}

uint64_t AMRManager::create_api_request_id()
{
  // create a api request id
  std::unique_lock<std::mutex> lk(request_mutex_);
  if (api_requst_id_ == UINT64_MAX) {
    api_requst_id_ = 1;
  }
  int id = api_requst_id_++;
  lk.unlock();
  return id;
}

bool AMRManager::get_string_return_value(uint64_t request_id, string& buf)
{
  printf("[amr_manager]:get_string_return_value, request_id = %ld\n", request_id);

  if (socket_return_value_.empty() == 1) {
    printf("[amr_manager]:No return value for socket\n");
    return false;
  }

  if (socket_return_value_.count(request_id) == 0) {
    printf("[amr_manager]:No api request id = %lu in the buffer\n", request_id);
    return false;
  }

  buf = socket_return_value_[request_id];
  uint32_t len = buf.size();
  printf("[amr_manager]:find return value, size = %d\n", len);

  return true;
}

bool AMRManager::convert_str_to_integer(string& str, int8_t& val)
{
  val = atoi(str.c_str());
  return true;
}

bool AMRManager::convert_str_to_integer32(string& str, uint32_t& val)
{
  val = atoi(str.c_str());
  return true;
}

bool AMRManager::convert_str_to_vector(string& str, vector<double>& info)
{
  string tmp;
  size_t start_index = 0;
  size_t current_index = str.find(SOCKET_MSG_BODY_SEPARATOR);
  while (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = str.substr(start_index, len);
      info.push_back(stod(tmp));
    }

    start_index = current_index + 1;
    current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != str.size()) {
    tmp = str.substr(start_index);
    info.push_back(stod(tmp));
  }
  return true;
}

void AMRManager::convert_str_to_status_info(string& str, uint8_t index, status_info& info)
{
  switch(index) {
    case 0:
      info.status_id = stoi(str);
      break;
    case 1:
    {
      uint8_t res = stoi(str);
      if (res == (uint8_t)BoolValue::TRUE) {
        info.amr_exception = true;
      } else {
        info.amr_exception = false;
      }
      break;
    }
    case 2:
      info.error_code = stoi(str);
      break;
    case 3:
      info.pose_point_x = stod(str);
      break;
    case 4:
      info.pose_point_y = stod(str);
      break;
    case 5:
      info.pose_point_z = stod(str);
      break;
    case 6:
      info.current_state = stoi(str);
      break;
    case 7:
      info.battery_level = stoi(str);
      break;
    case 8:
      info.linear_vel_x = stod(str);
      break;
    case 9:
      info.linear_vel_y = stod(str);
      break;
    case 10:
      info.linear_vel_z = stod(str);
      break;
    case 11:
      info.linear_acc_x = stod(str);
      break;
    case 12:
      info.linear_acc_y = stod(str);
      break;
    case 13:
      info.linear_acc_z = stod(str);
      break;
    case 14:
      info.angular_vel_x = stod(str);
      break;
    case 15:
      info.angular_vel_y = stod(str);
      break;
    case 16:
      info.angular_vel_z = stod(str);
      break;
    case 17:
      info.angular_acc_x = stod(str);
      break;
    case 18:
      info.angular_acc_y = stod(str);
      break;
    case 19:
      info.angular_acc_z = stod(str);
      break;
    case 20:
      info.map_resolution = stod(str);
      break;
    case 21:
      info.map_width = stoi(str);
      break;
    case 22:
      info.map_height = stoi(str);
      break;
  }
}

bool AMRManager::set_amr_status_info(string& str, status_info& info)
{
  string tmp;
  size_t start_index = 0;
  uint8_t index = 0;
  size_t current_index = str.find(SOCKET_MSG_BODY_SEPARATOR);
  while (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = str.substr(start_index, len);
      convert_str_to_status_info(tmp, index, info);
      index++;
    }

    start_index = current_index + 1;
    current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != str.size()) {
    tmp = str.substr(start_index);
    info.mileage = stod(tmp);
  }
  return true;
}

bool AMRManager::set_amr_state_changed_info(string& str, status_info& info)
{
  size_t start_index = 0;
  size_t next_start_index = 0;
  if (!confirm_separator(str, start_index)) {
    printf("[amr_manager]:Parse status change id failed\n");
    return false;
  }

  string sub_str = parse_first_sub_string(str, start_index, next_start_index);
  uint8_t status_change_id = stoi(sub_str);
  info.status_id = status_change_id;

  switch((StatusID)info.status_id) {
    case StatusID::State_Machine:
    {
      start_index = next_start_index;
      sub_str = parse_first_sub_string(str, start_index, next_start_index);

      if (status_change_id == (uint8_t)StatusID::Battery_Level) {
        info.battery_level = stoi(sub_str);
      } else if (status_change_id == (uint8_t)StatusID::State_Machine) {
        info.current_state = stoi(sub_str);
      }
      break;
    }
    default:
      printf("[amr_manager]:Invalid status id\n");
      break;
  }
  return true;
}

//from start index, confrim if there is a separator
bool AMRManager::confirm_separator(string& str, size_t start_index)
{
  size_t current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  if (current_index == string::npos) {
    return false;
  }

  return true;
}

//from start index, find the first sub string until separator or end
string AMRManager::parse_first_sub_string(string& str, size_t start_index, size_t& next_start_index)
{
  string sub_str;
  size_t str_len = str.length();
  if (start_index >= str_len) {
    printf("[amr_manager]:parse sub string failed because start index exceeds str len\n");
    return "";
  }
  size_t current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  if (current_index == string::npos) {
    sub_str = str.substr(start_index);
    next_start_index = current_index;
    return sub_str;
  }

  uint16_t len = current_index - start_index;
  sub_str = str.substr(start_index, len);
  next_start_index = current_index + 1;
  return sub_str;
}

string AMRManager::convert_api_id_to_string(uint64_t api_id)
{
  switch((amr_api::APIID)api_id) {
    case amr_api::APIID::InitAMR:
      return "init_amr";
    case amr_api::APIID::ReleaseAMR:
      return "release_amr";
    case amr_api::APIID::GetMap:
      return "get_map";
    case amr_api::APIID::GetAMRPose:
      return "get_amr_pose";
    case amr_api::APIID::GetAMRStatus:
      return "get_amr_status";
    case amr_api::APIID::SendCmd:
      return "send_cmd";
    case amr_api::APIID::SendSubCmd:
      return "send_subcmd";
    case amr_api::APIID::RegisterAMRMotionPathCB:
      return "register_amr_motion_path_cb";
    case amr_api::APIID::RegisterCommandStatusCB:
      return "register_command_status_cb";
    case amr_api::APIID::RegisterAMRStateCB:
      return "register_amr_state_cb";
    case amr_api::APIID::EnableDeveloperMode:
      return "enable_developer_mode";
    case amr_api::APIID::ME_Completed:
      return "me_completed";
    case amr_api::APIID::AddMarkedNarrowArea:
      return "add_marked_narrow_area";
    case amr_api::APIID::AddMarkedPoint:
      return "add_marked_point";
    case amr_api::APIID::GetMarkedNarrowAreaList:
      return "get_marked_narrow_area_list";
    case amr_api::APIID::GetMarkedPointList:
      return "get_marked_point_list";
    case amr_api::APIID::DeleteMarkedNarrowArea:
      return "delete_marked_narrow_area";
    case amr_api::APIID::DeleteMarkedPoint:
      return "delete_marked_point";
    case amr_api::APIID::ChangeMode:
      return "change_mode";
    case amr_api::APIID::AdjustAngle:
      return "adjust_angle";
    case amr_api::APIID::AdjustLinearOdom:
      return "adjust_linear_odom";
    case amr_api::APIID::CheckAnchorPoint:
      return "check_anchor_point";
    case amr_api::APIID::AddWaypoint:
      return "add_waypoint";
    case amr_api::APIID::RemoveWaypoint:
      return "remove_waypoint";
    case amr_api::APIID::GetWaypointIDList:
      return "get_waypoint_id_list";
    case amr_api::APIID::GetWaypoint:
      return "get_waypoint";
    case amr_api::APIID::AddVirtualPath:
      return "add_virtual_path";
    case amr_api::APIID::RemoveVirtualPath:
      return "remove_virtual_path";
    case amr_api::APIID::GetVirtualPath:
      return "get_virtual_path";
    case amr_api::APIID::AddTargetWaypoint:
      return "add_target_waypoint";
    default:
      printf("[amr_manager]:Invalid api id = %lu\n", api_id);
      break;
  }
  return "";
}

void AMRManager::send_msg(uint64_t api_request_id, string& msg_str)
{
  uint32_t len = msg_str.length();
  uint32_t size = len + 1;
  //printf("[amr_manager]:send_msg, size = %d\n", size);

  char* msg_body = new char[size];
  memset(msg_body, 0x00, size);
  if (len > 0) {
    memcpy(msg_body, msg_str.c_str(), len);
  }
  msg_body[len] = '\0';
  //printf("[amr_manager]:msg_body(), size = %ld\n", sizeof(msg_body));

  send_socket_msg(api_request_id, msg_body);
  delete msg_body;
}

void AMRManager::call_void_api(uint64_t api_request_id, uint8_t api_id)
{
  string api_id_str = to_string(api_id);
  send_msg(api_request_id, api_id_str);
}

void AMRManager::call_cmd_api(
        uint64_t api_request_id,
        uint8_t api_id,
        Command cmd,
        vector<amr_pose>& goal)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string((uint8_t)cmd));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);

  uint32_t goal_size = goal.size();
  for (uint32_t i = 0; i < goal_size; i++) {
    amr_pose pose = goal[i];
    double x = pose.x;
    msg_str.append(to_string(x));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    double y = pose.y;
    msg_str.append(to_string(y));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    double angle = pose.angle;
    msg_str.append(to_string(angle));
    if (i != (goal_size -1)) {
      msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    }
  }
  printf("[amr_manager]:call cmd api, goal size = %d\n", goal_size);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_subcmd_api(
        uint64_t api_request_id,
        uint8_t api_id,
        SubCommand cmd)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string((uint8_t)cmd));

  printf("[amr_manager]:call_subcmd_api, sub_cmd = %s\n",
           StringUtil::subcmd_to_string((int)cmd).c_str());
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_amr_pose_api(uint64_t api_request_id, uint8_t api_id)
{
  string msg_str = to_string(api_id);

  printf("[amr_manager]:call_amr_pose_api\n");
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_amr_status_api(uint64_t api_request_id, uint8_t api_id)
{
  string msg_str = to_string(api_id);

  printf("[amr_manager]:call_amr_status_api\n");
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_develop_mode_api(uint64_t api_request_id, uint8_t api_id, bool enable)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  uint8_t tmp = enable ? 1 : 0;
  msg_str.append(to_string(tmp));

  string res = enable ? "enable" : "disable";
  printf("[amr_manager]:call_develop_mode_api, %s develop mode\n", res.c_str());
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_add_marked_narrow_area_api(
  uint64_t api_request_id, uint8_t api_id, narrow_area* area)
{
  string msg_str = to_string(api_id);
  if (area != nullptr) {
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->x1));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->y1));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->x2));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->y2));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->x3));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->y3));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->x4));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(area->y4));
  }

  printf("[amr_manager]:call_add_marked_narrow_area_api, narrow area = %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f\n",
          area->x1, area->y1, area->x2, area->y2, area->x3, area->y3,area->x4, area->y4);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_add_marked_point_api(
  uint64_t api_request_id, uint8_t api_id, amr_pose* point)
{
  string msg_str = to_string(api_id);
  if (point != nullptr) {
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(point->x));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(point->y));
    msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    msg_str.append(to_string(point->angle));
  }

  printf("[amr_manager]:call_add_marked_point_api, marked point = %.2f, %.2f, %.2f\n",
           point->x, point->y, point->angle);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_get_marked_narrow_area_id_list_api(
  uint64_t api_request_id, uint8_t api_id)
{
  string msg_str = to_string(api_id);

  printf("[amr_manager]:call_get_marked_narrow_area_id_list_api\n");
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_get_marked_point_list_api(
  uint64_t api_request_id, uint8_t api_id, uint32_t narrow_area_id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(narrow_area_id));

  printf("[amr_manager]:call_get_marked_point_list_api, narrow_area_id = %d\n", narrow_area_id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_delete_marked_narrow_area_api(
  uint64_t api_request_id, uint8_t api_id, uint32_t narrow_area_id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(narrow_area_id));

  printf("[amr_manager]:call_delete_marked_narrow_area_api, narrow_area_id = %d\n", narrow_area_id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_delete_marked_point_api(
  uint64_t api_request_id, uint8_t api_id, amr_pose& point)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(point.x));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(point.y));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(point.angle));

  printf("[amr_manager]:call_delete_marked_point_api, marked point = %.2f, %.2f, %.2f\n",
           point.x, point.y, point.angle);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_change_mode_api(
  uint64_t api_request_id, uint8_t api_id, uint8_t mode)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(mode));

  printf("[amr_manager]:call_change_mode_api, mode = %d\n", mode);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_adjust_angle_api(
  uint64_t api_request_id, uint8_t api_id, double angle)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(angle));

  printf("[amr_manager]:call_adjust_angle_api, angle = %f\n", angle);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_adjust_linear_odom_api(
  uint64_t api_request_id, uint8_t api_id, double odom)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(odom));

  printf("[amr_manager]:call_adjust_linear_odom_api, odom = %f\n", odom);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_add_waypoint_api(
  uint64_t api_request_id, uint8_t api_id, amr_pose& point)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(point.x));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(point.y));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(point.angle));

  printf("[amr_manager]:call_add_waypoint_api, waypoint = %.2f, %.2f, %.2f\n",
           point.x, point.y, point.angle);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_remove_waypoint_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint32_t waypoint_id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(waypoint_id));

  printf("[amr_manager]:call_remove_waypoint_api, waypoint_id = %d\n", waypoint_id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_get_waypoint_id_list_api(
  uint64_t api_request_id, uint8_t api_id)
{
  string msg_str = to_string(api_id);

  printf("[amr_manager]:call_get_waypoint_id_list_api\n");
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_get_waypoint_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint32_t waypoint_id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(waypoint_id));

  printf("[amr_manager]:call_get_waypoint_api, waypoint_id = %d\n", waypoint_id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_add_virtual_path_api(
        uint64_t api_request_id,
        uint8_t api_id,
        vector<uint32_t>& path)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);

  uint32_t path_size = path.size();
  for (uint32_t i = 0; i < path_size; i++) {
    msg_str.append(to_string(path[i]));
    if (i != (path_size -1)) {
      msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    }
  }
  printf("[amr_manager]:call_add_virtual_path_api, path size = %d\n", path_size);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_remove_virtual_path_api(
        uint64_t api_request_id,
        uint8_t api_id,
        vector<uint32_t>& path)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);

  uint32_t path_size = path.size();
  for (uint32_t i = 0; i < path_size; i++) {
    msg_str.append(to_string(path[i]));
    if (i != (path_size -1)) {
      msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
    }
  }
  printf("[amr_manager]:call_remove_virtual_path_api, path size = %d\n", path_size);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_get_virtual_path_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint32_t waypoint_id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(waypoint_id));

  printf("[amr_manager]:call_get_virtual_path_api, waypoint_id = %d\n", waypoint_id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_record_compensated_position_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint32_t id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(id));

  printf("[amr_manager]:call_record_compensated_position_api, waypoint id = %d\n", id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_remove_compensated_position_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint32_t id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(id));

  printf("[amr_manager]:call_remove_compensated_position_api, waypoint id = %d\n", id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_get_compensated_position_list_api(
  uint64_t api_request_id, uint8_t api_id)
{
  string msg_str = to_string(api_id);

  printf("[amr_manager]:call_get_compensated_position_list_api\n");
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_compensate_position_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint32_t id)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(id));

  printf("[amr_manager]:call_compensate_position_api, waypoint id = %d\n", id);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_set_arm_mode_api(
        uint64_t api_request_id,
        uint8_t api_id,
        uint8_t mode)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(mode));

  printf("[amr_manager]:call_set_arm_mode_api, mode = %d\n", mode);
  send_msg(api_request_id, msg_str);
}

void AMRManager::call_arm_tcp_pose_api(
        uint64_t api_request_id,
        uint8_t api_id,
        double x, double y, double z, double rx, double ry, double rz)
{
  string msg_str = to_string(api_id);
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(x));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(y));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(z));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(rx));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(ry));
  msg_str.append(SOCKET_MSG_BODY_SEPARATOR);
  msg_str.append(to_string(rz));

  printf("[amr_manager]:call_arm_tcp_pose_api\n");
  send_msg(api_request_id, msg_str);
}

uint8_t AMRManager::parse_api_id(string msg_body)
{
  string tmp;
  size_t current_index = msg_body.find(SOCKET_MSG_BODY_SEPARATOR);
  if (current_index != string::npos) {
    tmp = msg_body.substr(0, current_index);
  } else {
    tmp = msg_body.substr(0);
  }

  uint32_t len = tmp.length();

  if (len == 0) {
    printf("[amr_manager]:get api id failed because msg body is invalid\n");
    return 0;
  }

  uint8_t result = stoi(tmp);
  printf("[amr_manager]:parse api id = %s\n", StringUtil::api_id_to_string(result).c_str());
  return result;
}

bool AMRManager::parse_api_return_value(string& msg, string& val)
{
  size_t current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  if (current_index == string::npos) {
    printf("[amr_manager]:get api return value failed\n");
    return false;
  }

  size_t start_index = current_index + 1;
  val = msg.substr(start_index);

  uint32_t len = val.size();
  if (len < SOCKET_MSG_SIZE_MAX) {
    printf("[amr_manager]:get api return val, len = %d\n", len);
  }
  return true;
}

bool AMRManager::set_amr_pose(string& api_return_value, amr_pose& pose)
{
  vector<double> pose_info;
  bool res = convert_str_to_vector(api_return_value, pose_info);
  if (!res) {
    printf("[amr_manager]:Get amr pose information failed\n");
    return false;
  }

  uint8_t pose_len = pose_info.size();
  if (pose_len != 3) {
    printf("[amr_manager]:Get pose failed because size = %d is error\n", pose_len);
    return false;
  }

  pose.x = pose_info[0];
  pose.y = pose_info[1];
  pose.angle = pose_info[2];
  printf("[amr_manager]:Get pose success, pose = %.2f, %.2f, %.2f\n", pose.x, pose.y, pose.angle);
  return true;
}

bool AMRManager::set_command_status(string& api_return_value, Command& cmd, CmdStatus& result)
{
  size_t start_index = 0;
  size_t current_index = api_return_value.find(SOCKET_MSG_BODY_SEPARATOR);
  if (current_index == string::npos) {
    printf("[amr_manager]:Parse command status failed\n");
    return false;
  }

  uint16_t len = current_index - start_index;
  string val = api_return_value.substr(start_index, len);
  cmd = (Command)stoi(val);

  start_index = current_index + 1;
  current_index = api_return_value.find(SOCKET_MSG_BODY_SEPARATOR, start_index);

  if (current_index != string::npos) {
    uint16_t len = current_index - start_index;
    val = api_return_value.substr(start_index, len);
  } else {
    val = api_return_value.substr(start_index);
  }

  uint8_t tmp = stoi(val);
  printf("[amr_manager]:Set command status, cmd = %s, status = %s\n",
          StringUtil::cmd_to_string((uint8_t)cmd).c_str(), StringUtil::cmd_status_to_string(tmp).c_str());
  if (tmp == (uint8_t)CmdStatus::SUCCEEDED) {
    result = CmdStatus::SUCCEEDED;
  } else {
    result = CmdStatus::FAILED;
  }
  return true;
}

bool AMRManager::set_map(string& str, grid_map& map)
{
  string tmp;
  size_t start_index = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  float resolution = 0.0;

  //get width
  size_t current_index = str.find(SOCKET_MSG_BODY_SEPARATOR);
  if (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = str.substr(start_index, len);
      width = stoi(tmp);
    }
  } else {
    return false;
  }

  //get heigth
  start_index = current_index + 1;
  current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  if (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = str.substr(start_index, len);
      height = stoi(tmp);
    }
  } else {
    return false;
  }

  //get resolution
  start_index = current_index + 1;
  current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  if (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = str.substr(start_index, len);
      resolution = stod(tmp);
    }
  } else {
    return false;
  }

  //get data
  vector<int8_t> info;
  start_index = current_index + 1;
  current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  while (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = str.substr(start_index, len);
      info.push_back(stoi(tmp));
    }

    start_index = current_index + 1;
    current_index = str.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  }
  if (start_index != str.size()) {
    tmp = str.substr(start_index);
    info.push_back(stoi(tmp));
  }

  map.width = width;
  map.height = height;
  map.resolution = resolution;
  uint64_t map_size = info.size();
  if ((map_size != width * height)) {
    printf("[amr_manager]:Convert map failed because malloc map size is small,"
           "map size = %ld, width = %d, height = %d\n",
            map_size, width, height);
  }
  for (uint64_t i = 0; i < map_size; i++) {
    map.data[i] = info[i];
  }
  printf("[amr_manager]:Convert map success,"
           "map size = %ld, width = %d, height = %d, resolution = %f\n",
            map_size, width, height, resolution);
  return true;
}

bool AMRManager::set_narrow_area_list(string& str, narrow_area* list, uint8_t& count)
{
  //api_result + "," + narrow_area_id + "," + narrow_area.x1 + "," + "," + narrow_area.y1 + ...
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Get narrow area list failed\n");
    return false;
  }

  uint32_t len = info.size();
  uint8_t api_result = (uint8_t)info[0];
  count = 0;
  for (uint32_t i = 1 ; i < len; i += 9) {
    list->id = (uint8_t)info[0 + i];
    list->x1 = info[1 + i];
    list->y1 = info[2 + i];
    list->x2 = info[3 + i];
    list->y2 = info[4 + i];
    list->x3 = info[5 + i];
    list->y3 = info[6 + i];
    list->x4 = info[7 + i];
    list->y4 = info[8 + i];
    list++;
    count++;
    printf("[amr_manager]:Get narrow area id = %d,"
           "narrow area = %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f",
          list->id, list->x1, list->y1, list->x2, list->y2,
          list->x3, list->y3, list->x4, list->y4);
  }
  printf("[amr_manager]:Get narrow area list, count = %d, API result = %d\n",
          count, api_result);
  if (count == 0) {
    return false;
  }
  return true;
}

bool AMRManager::set_marked_point_list(string& str, amr_pose* list)
{
  //api_result + "," + "," + point.x + "," + "," + point.y + "," + point.angle + ...
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Get marked point list failed\n");
    return false;
  }

  uint32_t len = info.size();
  uint8_t count = 0;
  uint8_t api_result = (uint8_t)info[0];
  for (uint32_t i = 1 ; i < len; i += 3) {
    list->x = info[0 + i];
    list->y = info[1 + i];
    list->angle = info[2 + i];
    list++;
    count++;
    printf("[amr_manager]:Get marked point = %.2f, %.2f, %.2f",
          list->x, list->y, list->angle);
  }
  printf("[amr_manager]:Get marked point list, count = %d\n, API result = %d", count, api_result);
  if (count == 0) {
    return false;
  }
  return true;
}

bool AMRManager::set_waypoint_id_list(string& str, uint32_t* list, uint32_t& count)
{
  //api_result + "," + waypoint_id + "," + waypoint_id + ...
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Get waypoint id list failed\n");
    return false;
  }

  uint32_t len = info.size();
  uint8_t api_result = (uint8_t)info[0];
  count = len - 1;
  for (uint32_t i = 1 ; i < len; i ++) {
    *(list + i - 1) = (uint32_t)info[i];
  }
  printf("[amr_manager]:Get waypoint id list, count = %d, API result = %d\n", count, api_result);
  if (count == 0) {
    return false;
  }
  return true;
}

bool AMRManager::set_waypoint(string& str, amr_pose& point)
{
  //api_result + "," + waypoint.x + "," + waypoint.y + "," + waypoint.angle
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Get waypoint failed\n");
    return false;
  }

  uint32_t len = info.size();
  if (len != 4) {
    printf("[amr_manager]:Get waypoint failed because size is %d\n", len);
    return false;
  }

  uint8_t api_result = (uint8_t)info[0];
  if (api_result == (uint8_t)CmdStatus::FAILED) {
    printf("[amr_manager]:Get waypoint failed, API result is false\n");
    return false;
  }
  point.x = info[1];
  point.y = info[2];
  point.angle = info[3];
  
  printf("[amr_manager]:Get waypoint = %.2f, %.2f, %.2f, API result = %d\n",
          point.x, point.y, point.angle, api_result);
  return true;
}

bool AMRManager::set_virtual_path(string& str, uint32_t* buf, uint32_t& count)
{
  //api_result + "," + adjacent_waypoint + "," + adjacent_waypoint + ...
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Set virtual path failed\n");
    return false;
  }

  uint32_t len = info.size();
  uint8_t api_result = (uint8_t)info[0];
  count = len - 1;
  for (uint32_t i = 1 ; i < len; i ++) {
    *(buf + i - 1) = (uint32_t)info[i];
  }
  printf("[amr_manager]:Set virtual path, count = %d, API result = %d\n", count, api_result);
  if (count == 0) {
    return false;
  }
  return true;
}

bool AMRManager::set_arm_tcp_pose(string& str, double* pose, uint32_t& size)
{
  //api_result + "," + x + "," + y + "," + z + "," + rx + "," + ry + "," + rz
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Get ARM tcp pose failed\n");
    return false;
  }

  uint32_t len = info.size();
  uint8_t api_result = (uint8_t)info[0];
  size = len - 1;
  for (uint32_t i = 1 ; i < len; i ++) {
    *(pose + i - 1) = info[i];
  }
  printf("[amr_manager]:Get ARM tcp pose, size = %d, API result = %d\n", size, api_result);
  if (size != 6) {
    return false;
  }
  return true;
}

void AMRManager::print_api_duration(uint8_t api_id, chrono::steady_clock::time_point start)
{
  chrono::steady_clock::time_point end = chrono::steady_clock::now();
  chrono::steady_clock::duration duration = end - start;
  uint64_t millis = chrono::duration_cast<chrono::milliseconds>(duration).count();

  printf("[amr_manager]:The duration of %s is %ld ms\n",
         StringUtil::api_id_to_string(api_id).c_str(), millis);
}

bool AMRManager::is_waypoint_invalid(amr_pose& point)
{
  grid_map map;
  bool result = get_map_info(map);
  if (result) {
    uint32_t max_width = map.width * map.resolution;
    uint32_t max_height = map.height * map.resolution;
    if ((point.x > max_width) || (point.y > max_height)) {
      return true;
    }
  }
  return false;
}

bool AMRManager::get_map_info(grid_map& map)
{
  uint64_t api_request_id = create_api_request_id();
  uint8_t api_id = (uint8_t)APIID::GetMap;
  call_void_api(api_request_id, api_id);

  wait(api_request_id);

  string msg;
  bool res = get_string_return_value(api_request_id, msg);
  if (!res) {
    printf("[amr_manager]:Get map failed due to no return value\n");
    return false;
  }
    
  string tmp;
  size_t start_index = 0;

  //get width
  size_t current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR);
  if (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = msg.substr(start_index, len);
      map.width = stoi(tmp);
    }
  } else {
    printf("[amr_manager]:Get map failed because map width is invalid\n");
    return false;
  }

  //get heigth
  start_index = current_index + 1;
  current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  if (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = msg.substr(start_index, len);
      map.height = stoi(tmp);
    }
  } else {
    printf("[amr_manager]:Get map failed because map height is invalid\n");
    return false;
  }

  //get resolution
  start_index = current_index + 1;
  current_index = msg.find(SOCKET_MSG_BODY_SEPARATOR, start_index);
  if (current_index != string::npos) {
    if (current_index > start_index) {
      size_t len = current_index - start_index;
      tmp = msg.substr(start_index, len);
      map.resolution = stod(tmp);
    }
  } else {
    printf("[amr_manager]:Get map failed because map resolution is invalid\n");
    return false;
  }

  return true;
}

bool AMRManager::set_compensated_position_list(string& str, uint32_t* list, uint32_t& count)
{
  //api_result + "," + position_id + "," + position_id + ...
  vector<double> info;
  bool res = convert_str_to_vector(str, info);
  if (!res) {
    printf("[amr_manager]:Get compensated position list failed\n");
    return false;
  }

  uint32_t len = info.size();
  uint8_t api_result = (uint8_t)info[0];
  count = len - 1;
  for (uint32_t i = 1 ; i < len; i ++) {
    *(list + i - 1) = (uint32_t)info[i];
  }
  printf("[amr_manager]:Get compensated position list, count = %d, API result = %d\n", count, api_result);
  if (count == 0) {
    return false;
  }
  return true;
}
} //namespace
