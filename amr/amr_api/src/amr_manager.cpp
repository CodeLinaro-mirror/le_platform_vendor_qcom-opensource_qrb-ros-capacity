/*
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

namespace amr_api
{
static std::map<uint64_t, string> socket_return_value_;
static motion_pose_changed_func_t motion_pose_changed_callback_;
static command_status_completed_func_t cmd_status_completed_callback_;
static amr_status_changed_func_t amr_status_changed_callback_;

AMRManager* AMRManager::m_AMRManager = new (std::nothrow) AMRManager();

AMRManager::AMRManager()
{
}

AMRManager::~AMRManager()
{
}

AMRManager* AMRManager::get_instance()
{
  printf("[amr_manager]:get_instance\n");
  return m_AMRManager;
}

bool AMRManager::init_amr()
{
  printf("[amr_manager]:init_amr\n");
  return false;
}

bool AMRManager::release_amr()
{
  printf("[amr_manager]:release_amr\n");
  return false;
}

CmdStatus AMRManager::send_cmd(Command cmd, double* buf, int len)
{
  printf("[amr_manager]:send_cmd\n");
  return (CmdStatus)1;
}

CmdStatus AMRManager::send_subcmd(SubCommand cmd)
{
  printf("[amr_manager]:send_subcmd\n");

  return (CmdStatus)1;
}

bool AMRManager::me_completed()
{
  printf("[amr_manager]:me_completed\n");

  return false;
}

bool AMRManager::get_map(grid_map& map)
{
  printf("[amr_manager]:get_map\n");

  return true;
}

bool AMRManager::get_amr_pose(amr_pose& pose)
{
  printf("[amr_manager]:get_amr_pose\n");

  return true;
}

bool AMRManager::get_amr_status(status_info& info)
{
  printf("[amr_manager]:get_amr_status\n");

  return true;
}

void AMRManager::register_amr_status_cb(amr_status_changed_func_t f)
{
  printf("[amr_manager]:register_amr_status_cb\n");

}

void AMRManager::register_amr_motion_path_cb(motion_pose_changed_func_t f)
{
  printf("[amr_manager]:register_amr_motion_path_cb\n");

}

void AMRManager::register_command_status_cb(command_status_completed_func_t f)
{
  printf("[amr_manager]:register_command_status_cb\n");

}

void AMRManager::set_developer_mode(bool enable)
{
  printf("[amr_manager]:Set developer mode: %d\n", enable ? 1 : 0);
}

int8_t AMRManager::add_marked_narrow_area(narrow_area* area)
{
  return 0;
}

int8_t AMRManager::add_marked_point(amr_pose* point)
{
  return 0;
}

uint8_t AMRManager::get_marked_narrow_area_list(narrow_area* list)
{
  return 0;
}

bool AMRManager::get_marked_point_list(uint32_t narrow_area_id, amr_pose* list)
{
  return true;
}

bool AMRManager::delete_marked_narrow_area(uint32_t id)
{
  return false;
}

bool AMRManager::delete_marked_point(amr_pose& point)
{
  return false;
}

void AMRManager::init_socket()
{
}

void AMRManager::release_socket()
{
}

void AMRManager::send_socket_msg(uint64_t id, char* msg_body)
{
}

void AMRManager::receive_socket_msg()
{
}

void AMRManager::wait(uint64_t id)
{
}

void AMRManager::notify(uint64_t id)
{
}

void AMRManager::parse_socket_msg_to_api(uint64_t api_request_id, string msg_body)
{
}

uint64_t AMRManager::create_api_request_id()
{
  return 0;
}

bool AMRManager::get_string_return_value(uint64_t request_id, string& buf)
{
  return true;
}

bool AMRManager::convert_str_to_integer(string& str, int8_t& val)
{
  return true;
}

bool AMRManager::convert_str_to_vector(string& str, vector<double>& info)
{
  return true;
}

void AMRManager::convert_str_to_status_info(string& str, uint8_t index, status_info& info)
{
}

bool AMRManager::set_amr_status_info(string& str, status_info& info)
{
  return true;
}

bool AMRManager::set_amr_status_changed_info(string& str, status_info& info)
{
  return true;
}

//from start index, confrim if there is a separator
bool AMRManager::confirm_separator(string& str, size_t start_index)
{
  return true;
}

//from start index, find the first sub string until separator or end
string AMRManager::parse_first_sub_string(string& str, size_t start_index, size_t& next_start_index)
{
  return "";
}

string AMRManager::convert_api_id_to_string(uint64_t api_id)
{
  return "";
}

void AMRManager::send_msg(uint64_t api_request_id, string& msg_str)
{
}

void AMRManager::call_void_api(uint64_t api_request_id, uint8_t api_id)
{
}

void AMRManager::call_cmd_api(
        uint64_t api_request_id,
        uint8_t api_id,
        Command cmd,
        vector<amr_pose>& goal)
{
}

void AMRManager::call_subcmd_api(
        uint64_t api_request_id,
        uint8_t api_id,
        SubCommand cmd)
{
}

void AMRManager::call_amr_pose_api(uint64_t api_request_id, uint8_t api_id)
{
}

void AMRManager::call_amr_status_api(uint64_t api_request_id, uint8_t api_id)
{
}

void AMRManager::call_develop_mode_api(uint64_t api_request_id, uint8_t api_id, bool enable)
{
}

void AMRManager::call_add_marked_narrow_area_api(
  uint64_t api_request_id, uint8_t api_id, narrow_area* area)
{
}

void AMRManager::call_add_marked_point_api(
  uint64_t api_request_id, uint8_t api_id, amr_pose* point)
{
}

void AMRManager::call_get_marked_narrow_area_id_list_api(
  uint64_t api_request_id, uint8_t api_id)
{
}

void AMRManager::call_get_marked_point_list_api(
  uint64_t api_request_id, uint8_t api_id, uint32_t narrow_area_id)
{
}

void AMRManager::call_delete_marked_narrow_area_api(
  uint64_t api_request_id, uint8_t api_id, uint32_t narrow_area_id)
{
}

void AMRManager::call_delete_marked_point_api(
  uint64_t api_request_id, uint8_t api_id, amr_pose& point)
{
}

uint8_t AMRManager::parse_api_id(string msg_body)
{
  return 0;
}

bool AMRManager::parse_api_return_value(string msg, string& val)
{
  return true;
}

bool AMRManager::set_amr_pose(string& api_return_value, amr_pose& pose)
{
  return true;
}

bool AMRManager::set_command_status(string& api_return_value, Command& cmd, CmdStatus& result)
{
  return true;
}

bool AMRManager::set_map(string& str, grid_map& map)
{
  return true;
}

bool AMRManager::set_narrow_area_list(string& str, narrow_area* list, uint8_t& count)
{
  //api_result + "," + narrow_area_id + "," + narrow_area.x1 + "," + "," + narrow_area.y1 + ...
  return true;
}

bool AMRManager::set_marked_point_list(string& str, amr_pose* list)
{
  //api_result + "," + "," + point.x + "," + "," + point.y + "," + point.angle + ...
  return true;
}
} //namespace
