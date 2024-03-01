/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_manager.hpp"
#include "amr_manager_c.hpp"

namespace amr_api_c
{
using namespace amr_api;

//AMRManager amr_manager;

class AMRManager* amr_manager = AMRManager::get_instance();

bool init_amr()
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->init_amr();
}

bool release_amr()
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->release_amr();
}

bool get_map(grid_map& map)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_map(map);
}

CmdStatus send_cmd(Command cmd, double* buf, int len)
{
  if (amr_manager == nullptr) {
    return CmdStatus::FAILED;
  }
  return amr_manager->get_instance()->send_cmd(cmd, buf, len);
}

CmdStatus send_subcmd(SubCommand cmd)
{
  if (amr_manager == nullptr) {
    return CmdStatus::FAILED;
  }
  return amr_manager->get_instance()->send_subcmd(cmd);
}

void register_amr_motion_path_cb(motion_pose_changed_func_t f)
{
  if (amr_manager == nullptr) {
    return;
  }
  amr_manager->get_instance()->register_amr_motion_path_cb(f);
}

void register_command_status_cb(command_status_completed_func_t f)
{
  if (amr_manager == nullptr) {
    return;
  }
  amr_manager->get_instance()->register_command_status_cb(f);
}

bool get_amr_pose(amr_pose& pose)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_amr_pose(pose);
}

bool get_amr_status(status_info& info)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_amr_status(info);
}

void register_amr_status_cb(amr_status_changed_func_t f)
{
  if (amr_manager == nullptr) {
    return;
  }
  amr_manager->get_instance()->register_amr_status_cb(f);
}

void set_developer_mode(bool enable)
{
  if (amr_manager == nullptr) {
    return;
  }
  amr_manager->get_instance()->set_developer_mode(enable);
}

bool me_completed()
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->me_completed();
}

int8_t add_marked_narrow_area(narrow_area* area)
{
  if (amr_manager == nullptr) {
    return 0;
  }
  return amr_manager->get_instance()->add_marked_narrow_area(area);
}

int8_t add_marked_point(amr_pose* point)
{
  if (amr_manager == nullptr) {
    return 0;
  }
  return amr_manager->get_instance()->add_marked_point(point);
}

uint8_t get_marked_narrow_area_list(narrow_area* list)
{
  if (amr_manager == nullptr) {
    return 0;
  }
  return amr_manager->get_instance()->get_marked_narrow_area_list(list);
}

bool get_marked_point_list(uint32_t narrow_area_id, amr_pose* list)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_marked_point_list(narrow_area_id, list);
}

bool delete_marked_narrow_area(uint32_t id)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->delete_marked_narrow_area(id);
}

bool delete_marked_point(amr_pose& point)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->delete_marked_point(point);
}

uint32_t add_waypoint(amr_pose& point)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->add_waypoint(point);
}

bool remove_waypoint(uint32_t id)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->remove_waypoint(id);
}

uint32_t get_waypoint_id_list(uint32_t* list)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_waypoint_id_list(list);
}

bool get_waypoint(uint32_t id, amr_pose& point)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_waypoint(id, point);
}

bool add_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->add_virtual_path(waypoint_id, buf, len);
}

bool remove_virtual_path(uint32_t waypoint_id, uint32_t* buf, uint32_t len)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->remove_virtual_path(waypoint_id, buf, len);
}

uint32_t get_virtual_path(uint32_t waypoint_id, uint32_t* buf)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->get_virtual_path(waypoint_id, buf);
}

uint32_t add_target_waypoint(amr_pose& point)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->add_target_waypoint(point);
}

bool record_compensated_position(uint32_t id)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->record_compensated_position(id);
}

bool compensate_position(uint32_t id)
{
  if (amr_manager == nullptr) {
    return false;
  }
  return amr_manager->get_instance()->compensate_position(id);
}
}//namespace amr_api_c
