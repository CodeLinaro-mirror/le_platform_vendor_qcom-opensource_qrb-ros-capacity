/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "marking_system/mannual_marker.hpp"


namespace navigator
{
MannualMarker::MannualMarker()
{

MannualMarker::~MannualMarker()
{
}

uint8_t MannualMarker::add_marked_narrow_area(narrow_area area)
{
  return 0;
}

bool MannualMarker::add_marked_point(uint8_t id, point_2d point1, point_2d point2)
{
  return true;
}

uint8_t MannualMarker::add_marked_point(point_2d point)
{
  return 0;
}

narrow_info* MannualMarker::get_marked_narrow_info(uint8_t id)
{
  auto info = narrow_info_list_.find(id);
  return &(info->second);
}

std::shared_ptr<narrow_info> MannualMarker::get_marked_narrow_info(uint8_t id) const
{
  auto info = narrow_info_list_.find(id);
  return std::make_shared<narrow_info>(info->second);
}

uint8_t MannualMarker::add_marked_narrow_area_and_point(
  narrow_area area, point_2d point1, point_2d point2)
{
  auto id = this->add_marked_narrow_area(area);
  return id;
}

std::map<uint8_t, narrow_info> MannualMarker::get_marked_narrow_info_list() const
{
  return narrow_info_list_;
}

std::shared_ptr<narrow_area> MannualMarker::get_marked_narrow_area(uint8_t id) const
{
  return std::make_shared<narrow_area>(info->area);
}

std::vector<point_2d> MannualMarker::get_marked_point_list(uint8_t id) const
{
  std::vector<point_2d> points;
  return points;
}

std::vector<uint8_t> MannualMarker::get_marked_narrow_area_id_list() const
{
  std::vector<uint8_t> ids;
  return ids;
}

uint8_t MannualMarker::is_point_in_narrow_area(point_2d point) const
{
  return 0;
}

bool MannualMarker::is_narrow_path(point_2d start_point, point_2d end_point) const
{
  return false;
}

uint8_t MannualMarker::get_new_narrow_area_index()
{
  int index = 0;
  return index + 1;
}

bool MannualMarker::delete_marked_narrow_area(uint8_t id)
{
  return false;
}

void MannualMarker::delete_all_marked_narrow_area()
{
}

bool MannualMarker::delete_all_marked_point(uint8_t id)
{
  return true;
}

bool MannualMarker::delete_marked_point(point_2d point)
{
  return false;
}

std::vector<point_2d> MannualMarker::get_all_marked_point_list() const
{
  return points;
}

bool MannualMarker::is_point_in_narrow_area(const narrow_area& area, point_2d& point) const
{
  return false;
}

bool MannualMarker::narrow_area_exist(narrow_area& area, uint8_t& index)
{
  return false;
}

bool MannualMarker::is_narrow_area_same(narrow_area& src, narrow_area& des)
{
  return false;
}

void MannualMarker::save_narrow_area()
{
}

bool MannualMarker::is_marked_point_invalid(std::shared_ptr<point_2d> point)
{
  return true;
}
}  // namespace navigator
