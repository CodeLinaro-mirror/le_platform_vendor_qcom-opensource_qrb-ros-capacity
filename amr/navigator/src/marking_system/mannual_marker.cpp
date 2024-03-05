/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "marking_system/mannual_marker.hpp"

#include <opencv2/opencv.hpp>

namespace navigator
{
MannualMarker::MannualMarker(
  std::shared_ptr<PathPublisher>& pub,
  std::shared_ptr<navigator::LaserFeatureROS>& nav)
  : narrow_path_pub_(pub),
    narrow_nav_(nav)
{
  storage_helper_ = std::make_shared<StorageHelper>(SAVE_FILE_PATH, BAKEUP_FILE_PATH);
  storage_helper_->load(narrow_info_list_);
  publish_marked_narrow_info();
}

MannualMarker::MannualMarker(
  std::shared_ptr<PathPublisher>& pub)
  : narrow_path_pub_(pub)
{
  storage_helper_ = std::make_shared<StorageHelper>(SAVE_FILE_PATH, BAKEUP_FILE_PATH);
  storage_helper_->load(narrow_info_list_);
  publish_marked_narrow_info();
}

MannualMarker::MannualMarker()
{
  storage_helper_ = std::make_shared<StorageHelper>(SAVE_FILE_PATH, BAKEUP_FILE_PATH);
  storage_helper_->load(narrow_info_list_);
}

MannualMarker::~MannualMarker()
{
  RCLCPP_INFO(logger_, "Destory MannualMarker");
  storage_helper_->save(narrow_info_list_);
}

uint8_t MannualMarker::add_marked_narrow_area(narrow_area area)
{
  uint8_t index;
  if (narrow_area_exist(area, index)) {
    RCLCPP_WARN(logger_, "Narrow area already exists(id=%d)", index);
    return index;
  }

  index = get_new_narrow_area_index();
  if (index == 0) {
    RCLCPP_WARN(logger_, "Add narrow area failed because the narrow area index is 0");
    return 0;
  }

  RCLCPP_INFO(logger_, "Get narrow area id=%d", index);

  narrow_info info;
  info.id = index;
  info.area = area;
  this->narrow_info_list_.emplace(index, std::move(info));

  save_narrow_area();

  return index;
}

bool MannualMarker::add_marked_point(uint8_t id, point_2d point1, point_2d point2)
{
  auto area = narrow_info_list_.find(id);
  if (area == narrow_info_list_.end()) {
    return false;
  }
  if (!is_point_in_narrow_area(area->second.area, point1) ||
      !is_point_in_narrow_area(area->second.area, point2)) {
    return false;
  }
  area->second.marked_point1 = std::make_shared<point_2d>(point1);
  area->second.marked_point2 = std::make_shared<point_2d>(point2);

  save_narrow_area();

  return true;
}

uint8_t MannualMarker::add_marked_point(point_2d point)
{
  auto id = is_point_in_narrow_area(point);
  if (id == 0) {
    RCLCPP_ERROR(logger_, "Point is not in the narrow area");
    return 0;
  }

  narrow_info * info = get_marked_narrow_info(id);
  if (info == nullptr) {
    RCLCPP_INFO(logger_, "Add point failed because narrow_info is nullptr");
    return 0;
  }
  if (is_marked_point_invalid(info->marked_point1)) {
    RCLCPP_INFO(logger_, "Add point1 of narrow info");
    info->marked_point1 = std::make_shared<point_2d>(point);
    save_narrow_area();
    return id;
  }

  if (info->marked_point2 == nullptr) {
    RCLCPP_INFO(logger_, "Add point2 of narrow info");
    info->marked_point2 = std::make_shared<point_2d>(point);
    save_narrow_area();
    return id;
  }
  return 0;
}

narrow_info* MannualMarker::get_marked_narrow_info(uint8_t id)
{
  auto info = narrow_info_list_.find(id);
  if (info == narrow_info_list_.end()) {
    return nullptr;
  }
  return &(info->second);
}

std::shared_ptr<narrow_info> MannualMarker::get_marked_narrow_info(uint8_t id) const
{
  auto info = narrow_info_list_.find(id);
  if (info == narrow_info_list_.end()) {
    return nullptr;
  }
  return std::make_shared<narrow_info>(info->second);
}

uint8_t MannualMarker::add_marked_narrow_area_and_point(
  narrow_area area, point_2d point1, point_2d point2)
{
  if (!is_point_in_narrow_area(area, point1) || !is_point_in_narrow_area(area, point2)) {
    return 0;
  }
  auto id = this->add_marked_narrow_area(area);
  if (id == 0) {
    return 0;
  }
  this->narrow_info_list_.at(id).marked_point1 = std::make_shared<point_2d>(point1);
  this->narrow_info_list_.at(id).marked_point2 = std::make_shared<point_2d>(point2);

  save_narrow_area();

  return id;
}

std::map<uint8_t, narrow_info> MannualMarker::get_marked_narrow_info_list() const
{
  return narrow_info_list_;
}

std::shared_ptr<narrow_area> MannualMarker::get_marked_narrow_area(uint8_t id) const
{
  auto info = get_marked_narrow_info(id);
  if (info == nullptr) {
    return nullptr;
  }
  return std::make_shared<narrow_area>(info->area);
}

std::vector<point_2d> MannualMarker::get_marked_point_list(uint8_t id) const
{
  std::vector<point_2d> points;
  auto info = get_marked_narrow_info(id);
  if (info == nullptr) {
    return points;
  }
  if (info->marked_point1 != nullptr) {
    points.emplace_back(*(info->marked_point1));
  }
  if (info->marked_point2 != nullptr) {
    points.emplace_back(*(info->marked_point2));
  }
  return points;
}

std::vector<uint8_t> MannualMarker::get_marked_narrow_area_id_list() const
{
  std::vector<uint8_t> ids;
  ids.reserve(narrow_info_list_.size());
  for (const auto& it : narrow_info_list_) {
    ids.emplace_back(it.first);
  }
  return ids;
}

uint8_t MannualMarker::is_point_in_narrow_area(point_2d point) const
{
  for (auto& info : narrow_info_list_) {
    if (is_point_in_narrow_area(info.second.area, point)) {
      return info.first;
    }
  }
  return 0;
}

bool MannualMarker::is_narrow_path(point_2d start_point, point_2d end_point) const
{
  auto id = is_point_in_narrow_area(start_point);
  if (id > 0 && is_point_in_narrow_area(end_point)) {
    return true;
  }
  return false;
}

uint8_t MannualMarker::get_new_narrow_area_index()
{
  uint8_t tmp[NARROW_AREA_ID_MAX_INDEX + 1] = {0};
  for (auto& info : narrow_info_list_) {
    uint8_t id = info.first;
    tmp[id] = id;
  }
  for (uint16_t i = NARROW_AREA_ID_START_INDEX; i < 256; i++) {
    if (tmp[i] == 0) {
      return i;
    }
  }
  return 0;
}

bool MannualMarker::delete_marked_narrow_area(uint8_t id)
{
  int count = this->narrow_info_list_.erase(id);
  if (count > 0) {
    save_narrow_area();
    return true;
  }
  return false;
}

void MannualMarker::delete_all_marked_narrow_area()
{
  narrow_info_list_.clear();
  save_narrow_area();
}

bool MannualMarker::delete_all_marked_point(uint8_t id)
{
  auto info = get_marked_narrow_info(id);
  if (info == nullptr) {
    return false;
  }
  info->marked_point1 = nullptr;
  info->marked_point2 = nullptr;
  save_narrow_area();
  return true;
}

bool MannualMarker::delete_marked_point(point_2d point)
{
  std::vector<point_2d> points;
  for (auto& info : narrow_info_list_) {
    if (info.second.marked_point1 != nullptr) {
      if (point.x == info.second.marked_point1->x && point.y == info.second.marked_point1->y) {
        info.second.marked_point1 = nullptr;
        save_narrow_area();
        return true;
      }
    }
    if (info.second.marked_point2 != nullptr) {
      if (point.x == info.second.marked_point2->x && point.y == info.second.marked_point2->y) {
        info.second.marked_point2 = nullptr;
        save_narrow_area();
        return true;
      }
    }
  }
  return false;
}

std::vector<point_2d> MannualMarker::get_all_marked_point_list() const
{
  std::vector<point_2d> points;
  for (const auto& info : narrow_info_list_) {
    if (info.second.marked_point1 != nullptr) {
      points.emplace_back(*(info.second.marked_point1));
    }
    if (info.second.marked_point2 != nullptr) {
      points.emplace_back(*(info.second.marked_point2));
    }
  }
  return points;
}

bool MannualMarker::is_marked_point(point_2d& point)
{
  std::vector<point_2d> points = get_all_marked_point_list();
  uint32_t len = points.size();
  for(uint32_t i = 0; i < len; i++) {
    point_2d p = points[i];
    RCLCPP_INFO(logger_, "marked point(%f,%f,%f) = point(%f,%f,%f)?",
               p.x, p.y, p.angle, point.x, point.y, point.angle);
    if ((p.x == point.x) && (p.y == point.y)) {
      return true;
    }
  }
  return false;
}

bool MannualMarker::check_anchor_point()
{
  bool res = narrow_nav_->check_anchor_point();
  return res;
}

bool MannualMarker::is_point_in_narrow_area(const narrow_area& area, point_2d& point) const
{
  std::vector<cv::Point2f> contour;
  contour.emplace_back(area.point1_x, area.point1_y);
  contour.emplace_back(area.point2_x, area.point2_y);
  contour.emplace_back(area.point3_x, area.point3_y);
  contour.emplace_back(area.point4_x, area.point4_y);

  if (cv::pointPolygonTest(contour, { float(point.x), float(point.y) }, false) >= 0) {
    return true;
  }
  return false;
}

bool MannualMarker::narrow_area_exist(narrow_area& area, uint8_t& index)
{
  for (const auto& it : narrow_info_list_) {
    narrow_info info = it.second;
    index = info.id;
    if (is_narrow_area_same(info.area, area)) {
      return true;
    }
  }
  return false;
}

bool MannualMarker::is_narrow_area_same(narrow_area& src, narrow_area& des)
{
  if ((src.point1_x == des.point1_x) &&
      (src.point1_y == des.point1_y) &&
      (src.point2_x == des.point2_x) &&
      (src.point2_y == des.point2_y) &&
      (src.point3_x == des.point3_x) &&
      (src.point3_y == des.point3_y) &&
      (src.point4_x == des.point4_x) &&
      (src.point4_y == des.point4_y)) {
        return true;
  }
  return false;
}

void MannualMarker::save_narrow_area()
{
  bool result = storage_helper_->save(narrow_info_list_);
  RCLCPP_INFO(logger_, "Save narrow area info %s", result ? "seccussfully" : "failed");
}

bool MannualMarker::is_marked_point_invalid(std::shared_ptr<point_2d> point)
{
  if (point == nullptr) {
    return true;
  }
  double x = point->x;
  double y = point->y;
  double angle = point->angle;
  if ((x == 0) && (y == 0) && (angle == 0)) {
    RCLCPP_INFO(logger_, "Marked point is 0, replace it");
    return true;
  }
  return false;
}

void MannualMarker::publish_marked_narrow_info()
{
  auto fun = [this]() -> void {
    while (1) {
      std::unique_lock<std::mutex> lck(timer_mtx_);
      if (timer_cv_.wait_for(lck, std::chrono::seconds(10)) == std::cv_status::timeout) {
        publish_narrow_info();
      }
    }
    RCLCPP_INFO(logger_, "timer thread exit");
  };
  thread_timer_ = std::make_shared<std::thread>(fun);
}

void MannualMarker::publish_narrow_info()
{
  narrow_area area;
  std::shared_ptr<point_2d> p1;
  std::shared_ptr<point_2d> p2;
  for (const auto& it : narrow_info_list_) {
    narrow_info info = it.second;
    area = info.area;
    p1 = info.marked_point1;
    p2 = info.marked_point2;
    uint8_t id = info.id;
    RCLCPP_DEBUG(logger_, "======== Narrow area id(%d) ==========", id);
    publish_info(p1, p2, area);
  }
}

void MannualMarker::publish_info(
  std::shared_ptr<point_2d> p1, std::shared_ptr<point_2d> p2, narrow_area& area)
{
  if ((p1 == nullptr) || (p2 == nullptr)) {
    RCLCPP_DEBUG(logger_, "Ingore to publish narrow info due to no narrow");
    return;
  }

  RCLCPP_DEBUG(logger_, "P1(%f,%f), P2(%f,%f), P3(%f,%f), P4(%f,%f)",
      area.point1_x, area.point1_y, area.point2_x, area.point2_y,
      area.point3_x, area.point3_y, area.point4_x, area.point4_y);

  std::vector<point_2d> list;
  point_2d p = {p1->x, p1->y, p1->angle};
  list.push_back(p);
  p = {p2->x, p2->y, p1->angle};
  list.push_back(p);
  narrow_path_pub_->publish_narrow_info(list, false);

  list.clear();

  //TODO: point sample has some error
  /*std::vector<point_2d> tmp = get_line_points(
    area.point1_x, area.point1_y, area.point2_x, area.point2_y);
  for (point_2d p: tmp) {
    list.push_back(p);
    RCLCPP_INFO(logger_, "L1=(%f,%f)", p.x, p.y);
  }
  tmp = get_line_points(
    area.point2_x, area.point2_y, area.point3_x, area.point3_y);
  for (point_2d p: tmp) {
    list.push_back(p);
    RCLCPP_INFO(logger_, "L2=(%f,%f)", p.x, p.y);
  }
  tmp = get_line_points(
    area.point3_x, area.point3_y, area.point4_x, area.point4_y);
  for (point_2d p: tmp) {
    list.push_back(p);
    RCLCPP_INFO(logger_, "L3=(%f,%f)", p.x, p.y);
  }
  tmp = get_line_points(
    area.point4_x, area.point4_y, area.point1_x, area.point1_y);
  for (point_2d p: tmp) {
    list.push_back(p);
    RCLCPP_INFO(logger_, "L4=(%f,%f)", p.x, p.y);
  }*/
  p = {area.point1_x, area.point1_y, 0};
  list.push_back(p);
  p = {area.point2_x, area.point2_y, 0};
  list.push_back(p);
  p = {area.point3_x, area.point3_y, 0};
  list.push_back(p);
  p = {area.point4_x, area.point4_y, 0};
  list.push_back(p);
  p = {area.point1_x, area.point1_y, 0};
  list.push_back(p);
  narrow_path_pub_->publish_narrow_info(list, true);
}

//TODO: there are some issues for this algorithm, it should be fixed if using it.
std::vector<point_2d> MannualMarker::get_linear_points(
  double x1, double y1, double x2, double y2)
{
  std::vector<point_2d> list;
  double interval = 0.05 * sqrt(2);

  double dist = sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 -y1));
  double theta;
  if (y2 != y1) {
    theta = asin((y2 - y1) / dist);
  } else {
    if (x2 > x1) {
      theta = 0;
    } else if (x2 < x1) {
      theta = M_PI;
    } else {
      RCLCPP_ERROR(logger_, "P1(%f, %f) and P2(%f, %f) are the same point",
           x1, y1, x2, y2);
      return list;
    }
  }
  uint32_t count = uint32_t(dist / interval) + 1;
  for (uint32_t i = 0; i < count; i++) {
    point_2d p;
    p.x = x1 + interval * cos(theta) * i;
    p.y = y1 + interval * sin(theta) * i;
    list.push_back(p);
  }
  point_2d p2;
  p2.x = x2;
  p2.y = y2;
  list.push_back(p2);
  return list;
}
}//namespace navigator
