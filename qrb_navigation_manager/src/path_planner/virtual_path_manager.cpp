/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/virtual_path_manager.hpp"
#include <cmath>
#include <memory>

using namespace std;

namespace qrb {
namespace navigation_manager {

VirtualPathManager::VirtualPathManager(
    std::shared_ptr<CostMap2DROS> &cost_map_generator)
    : cost_map_generator_(cost_map_generator) {
  RCLCPP_INFO(logger_, "Create VirtualPathManager");
  virtual_path_helper_ = std::make_shared<VirtualPathHelper>(
      NARROW_FILE_PATH, NARROW_BAKEUP_FILE_PATH);
  virtual_path_helper_->load(virtual_path_, bypassing_);
}

VirtualPathManager::~VirtualPathManager() {
  RCLCPP_INFO(logger_, "Destory VirtualPathManager");
  virtual_path_helper_->save(virtual_path_);
}

bool VirtualPathManager::is_valid(point_2d &point) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Current point is invalid because map does not exsit");
    return false;
  }

  if (is_unknown_cell(point)) {
    RCLCPP_WARN(logger_,
                "Current point is invalid because it is unknown");
    return false;
  }

  if (is_within_obstacle(point)) {
    RCLCPP_WARN(logger_,
                "Current point is invalid because it is an obstacle");
    return false;
  }

  return true;
}

uint32_t VirtualPathManager::add_waypoint(point_2d &point) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Add waypoint failed because map does not exsit");
    return 0;
  }

  if (is_unknown_cell(point)) {
    RCLCPP_WARN(logger_,
                "Add waypoint failed because current waypoint is unknown");
    return 0;
  }

  if (is_within_obstacle(point)) {
    RCLCPP_WARN(logger_,
                "Add waypoint failed because current waypoint is an obstacle");
    return 0;
  }

  if (is_nearby_obstacle(point)) {
    RCLCPP_WARN(
        logger_,
        "Add waypoint failed because the waypoint is close to the obstacle");
    return 0;
  }

  if (is_waypoint(point)) {
    return get_waypoint_id(point);
  }

  uint32_t id = get_new_waypoint_id();
  if (id == 0) {
    RCLCPP_WARN(logger_, "Add waypoint failed because the id is 0");
    return 0;
  }

  RCLCPP_INFO(logger_, "Create waypoint(%f,%f,%f) id=%d", point.x, point.y,
              point.angle, id);

  waypoint info;
  info.id = id;
  info.is_target = false;
  info.point.x = point.x;
  info.point.y = point.y;
  info.point.angle = point.angle;
  virtual_path_.emplace(id, std::move(info));
  save_virtual_path();
  return id;
}

bool VirtualPathManager::remove_waypoint(uint32_t id) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Remove waypoint failed because map does not exsit");
    return false;
  }

  int count = virtual_path_.erase(id);
  if (count > 0) {
    remove_adjacent_waypoint(id);
    save_virtual_path();
    return true;
  }
  return false;
}

bool VirtualPathManager::get_waypoint_id_list(vector<uint32_t> &list) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_,
                "Get waypoint id list failed because map does not exsit");
    return false;
  }

  for (auto &info : virtual_path_) {
    list.push_back(info.second.id);
  }
  if (list.size() != 0) {
    return true;
  } else {
    return false;
  }
}

bool VirtualPathManager::get_waypoint(uint32_t id, point_2d &point) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Get waypoint failed because map does not exsit");
    return false;
  }

  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    return false;
  }
  point.x = info->second.point.x;
  point.y = info->second.point.y;
  point.angle = info->second.point.angle;
  return true;
}

bool VirtualPathManager::get_waypoint(uint32_t id,
                                      map<uint32_t, waypoint> &virtual_path,
                                      point_2d &point) {
  auto info = virtual_path.find(id);
  if (info == virtual_path.end()) {
    return false;
  }
  point.x = info->second.point.x;
  point.y = info->second.point.y;
  point.angle = info->second.point.angle;
  return true;
}

bool VirtualPathManager::add_virtual_path(uint32_t id, vector<uint32_t> &ids) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Add virtual path failed because map does not exsit");
    return false;
  }

  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    RCLCPP_INFO(logger_, "no waypoint id = %d", id);
    return false;
  }

  uint32_t add_len = ids.size();
  for (uint32_t i = 0; i < add_len; i++) {
    uint32_t adj_id = ids[i];
    if (!is_waypoint_id(adj_id)) {
      RCLCPP_INFO(logger_, "no adjacent waypoint id = %d", adj_id);
      return false;
    }
  }

  vector<uint32_t> adjacent_waypoints = info->second.adjacent_waypoints;
  uint32_t len = adjacent_waypoints.size();
  for (uint32_t i = 0; i < add_len; i++) {
    uint32_t add_id = ids[i];
    bool add_flag = true;
    for (uint32_t j = 0; j < len; j++) {
      if (add_id == adjacent_waypoints[j]) {
        add_flag = false;
        break;
      }
    }
    if (add_flag) {
      if (is_path_nearby_obstacle(id, add_id)) {
        RCLCPP_INFO(logger_, "the virutal path(%d->%d) is nearby obstacle", id,
                    add_id);
        return false;
      }
      info->second.adjacent_waypoints.push_back(add_id);
      RCLCPP_INFO(logger_, "add adjacent waypoint id = %d", add_id);
      add_two_way_virtual_path(add_id, id);
    }
  }

  save_virtual_path();
  return true;
}

bool VirtualPathManager::force_add_virtual_path(uint32_t id, vector<uint32_t> &ids) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Force add virtual path failed because map does not exsit");
    return false;
  }

  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    RCLCPP_INFO(logger_, "no waypoint id = %d", id);
    return false;
  }

  uint32_t add_len = ids.size();
  for (uint32_t i = 0; i < add_len; i++) {
    uint32_t adj_id = ids[i];
    if (!is_waypoint_id(adj_id)) {
      RCLCPP_INFO(logger_, "no adjacent waypoint id = %d", adj_id);
      return false;
    }
  }

  vector<uint32_t> adjacent_waypoints = info->second.adjacent_waypoints;
  uint32_t len = adjacent_waypoints.size();
  for (uint32_t i = 0; i < add_len; i++) {
    uint32_t add_id = ids[i];
    bool add_flag = true;
    for (uint32_t j = 0; j < len; j++) {
      if (add_id == adjacent_waypoints[j]) {
        add_flag = false;
        break;
      }
    }
    if (add_flag) {
      info->second.adjacent_waypoints.push_back(add_id);
      RCLCPP_INFO(logger_, "add adjacent waypoint id = %d", add_id);
      add_two_way_virtual_path(add_id, id);
    }
  }

  save_virtual_path();
  return true;
}

void VirtualPathManager::add_two_way_virtual_path(uint32_t id,
                                                  uint32_t adjacent_id) {
  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    RCLCPP_INFO(logger_, "add_two_way_virtual_path, no waypoint id = %d", id);
    return;
  }

  if (!is_waypoint_id(adjacent_id)) {
    RCLCPP_INFO(logger_,
                "add_two_way_virtual_path, no adjacent waypoint id = %d", id);
    return;
  }

  vector<uint32_t> adjacent_waypoints = info->second.adjacent_waypoints;
  uint32_t len = adjacent_waypoints.size();
  bool add_flag = true;
  for (uint32_t j = 0; j < len; j++) {
    if (adjacent_id == adjacent_waypoints[j]) {
      add_flag = false;
      break;
    }
  }
  if (add_flag) {
    info->second.adjacent_waypoints.push_back(adjacent_id);
    RCLCPP_INFO(logger_,
                "add_two_way_virtual_path, add adjacent waypoint id = %d",
                adjacent_id);
    return;
  }
  RCLCPP_INFO(logger_, "this virtual path exist, ignore");
}

void VirtualPathManager::remove_two_way_virtual_path(uint32_t id,
                                                     uint32_t adjacent_id) {
  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    RCLCPP_INFO(logger_, "remove_two_way_virtual_path, no waypoint id = %d",
                id);
    return;
  }

  if (!is_waypoint_id(adjacent_id)) {
    RCLCPP_INFO(logger_,
                "remove_two_way_virtual_path, no adjacent waypoint id = %d",
                id);
    return;
  }

  for (auto iter = info->second.adjacent_waypoints.begin();
       iter != info->second.adjacent_waypoints.end(); iter++) {
    if (*iter == adjacent_id) {
      iter = info->second.adjacent_waypoints.erase(iter);
      RCLCPP_INFO(logger_, "remove adjacent waypoint id = %d", adjacent_id);
      return;
    }
  }
}

bool VirtualPathManager::remove_virtual_path(uint32_t id,
                                             vector<uint32_t> &ids) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_,
                "Remove virtual path failed because map does not exsit");
    return false;
  }

  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    RCLCPP_INFO(logger_, "no waypoint id = %d", id);
    return false;
  }

  uint32_t remove_len = ids.size();
  RCLCPP_INFO(logger_, "remove_len = %d", remove_len);
  for (uint32_t i = 0; i < remove_len; i++) {
    uint32_t adj_id = ids[i];
    RCLCPP_INFO(logger_, "adjacent waypoint id = %d", adj_id);
    if (!is_waypoint_id(adj_id)) {
      RCLCPP_INFO(logger_, "no adjacent waypoint id = %d", adj_id);
      return false;
    }
  }

  for (uint32_t i = 0; i < remove_len; i++) {
    uint32_t remove_id = ids[i];
    for (auto iter = info->second.adjacent_waypoints.begin();
         iter != info->second.adjacent_waypoints.end(); iter++) {
      if (*iter == remove_id) {
        iter = info->second.adjacent_waypoints.erase(iter);
        RCLCPP_INFO(logger_, "remove adjacent waypoint id = %d", remove_id);
        remove_two_way_virtual_path(remove_id, id);
        break;
      }
    }
  }
  save_virtual_path();
  return true;
}

bool VirtualPathManager::remove_waypoint_and_virtual_path() {
  std::map<uint32_t, waypoint>::iterator it = virtual_path_.begin();
  while (it != virtual_path_.end()) {
    it = virtual_path_.erase(it);
  }

  save_virtual_path();
  return true;
}

void VirtualPathManager::remove_adjacent_waypoint(uint32_t remove_id) {
  for (auto &info : virtual_path_) {
    uint32_t id = info.second.id;
    vector<uint32_t> adjacent_waypoints = info.second.adjacent_waypoints;
    uint32_t len = adjacent_waypoints.size();
    for (uint32_t i = 0; i < len; i++) {
      for (auto iter = info.second.adjacent_waypoints.begin();
           iter != info.second.adjacent_waypoints.end(); iter++) {
        if (*iter == remove_id) {
          iter = info.second.adjacent_waypoints.erase(iter);
          RCLCPP_INFO(logger_, "remove virtual path(%d -> %d)", id, remove_id);
          break;
        }
      }
    }
  }
}

bool VirtualPathManager::get_virtual_path(uint32_t id, vector<uint32_t> &ids) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_, "Get virtual path failed because map does not exsit");
    return false;
  }

  auto info = virtual_path_.find(id);
  if (info == virtual_path_.end()) {
    return false;
  }
  vector<uint32_t> adjacent_waypoints = info->second.adjacent_waypoints;
  uint32_t len = adjacent_waypoints.size();
  for (uint32_t i = 0; i < len; i++) {
    ids.push_back(adjacent_waypoints[i]);
  }
  return true;
}

void VirtualPathManager::set_bypassing_obstacle(bool val) {
  if (!map_exist()) {
    RCLCPP_WARN(logger_,
                "Set bypassing obstacle failed because map does not exsit");
    return;
  }

  bypassing_ = val;
  save_bypassing_obstacle(val);
}

bool VirtualPathManager::get_bypassing_obstacle() { return bypassing_; }

void VirtualPathManager::find_follow_path(point_2d &start_point,
                                          point_2d &end_point,
                                          vector<sub_path_info> &path) {
  if (!is_waypoint(end_point)) {
    RCLCPP_ERROR(
        logger_,
        "Target(%f,%f,%f) is not waypoint and find the follow path failed",
        end_point.x, end_point.y, end_point.angle);
    return;
  }
  waypoint end_waypoint;
  find_waypoint(end_point, end_waypoint);

  if (!near_waypoint(start_point)) {
    RCLCPP_ERROR(logger_,
                 "Start(%f,%f,%f) is not nearby a waypoint and find the follow "
                 "path failed",
                 start_point.x, start_point.y, start_point.angle);
    return;
  }

  waypoint start_waypoint;
  find_waypoint(start_point, start_waypoint);

  RCLCPP_INFO(logger_,
              "Find follow path from start(%f,%f)/(id=%d,%f,%f) to "
              "end(%f,%f)/(id=%d,%f,%f)",
              start_point.x, start_point.y, start_waypoint.id,
              start_waypoint.point.x, start_waypoint.point.y, end_point.x,
              end_point.y, end_waypoint.id, end_waypoint.point.x,
              end_waypoint.point.y);

  find_virtual_navigation_path(start_waypoint, end_waypoint, virtual_path_,
                               path);
}

void VirtualPathManager::compute_follow_path(point_2d &start_point,
                                             point_2d &end_point,
                                             vector<sub_path_info> &path,
                                             vector<uint32_t> &list) {
  if (!is_waypoint(start_point)) {
    RCLCPP_ERROR(
        logger_,
        "Start(%f,%f,%f) is not waypoint and find the follow path failed",
        start_point.x, start_point.y, start_point.angle);
    return;
  }

  if (!is_waypoint(end_point)) {
    RCLCPP_ERROR(
        logger_,
        "Target(%f,%f,%f) is not waypoint and find the follow path failed",
        end_point.x, end_point.y, end_point.angle);
    return;
  }

  waypoint end_waypoint;
  find_waypoint(end_point, end_waypoint);

  waypoint start_waypoint;
  find_waypoint(start_point, start_waypoint);

  RCLCPP_INFO(logger_,
              "Compute follow path from start(%f,%f)/(id=%d,%f,%f) to "
              "end(%f,%f)/(id=%d,%f,%f)",
              start_point.x, start_point.y, start_waypoint.id,
              start_waypoint.point.x, start_waypoint.point.y, end_point.x,
              end_point.y, end_waypoint.id, end_waypoint.point.x,
              end_waypoint.point.y);

  get_virtual_navigation_path(start_waypoint, end_waypoint, virtual_path_, path,
                              list);
}

void VirtualPathManager::save_virtual_path() {
  print_virtual_path();
  bool result = virtual_path_helper_->save(virtual_path_);
  RCLCPP_INFO(logger_, "Save virtual path %s",
              result ? "seccussfully" : "failed");
}

void VirtualPathManager::save_bypassing_obstacle(bool val) {
  bool result = virtual_path_helper_->save(virtual_path_, val);
  RCLCPP_INFO(logger_, "Save virtual path %s",
              result ? "seccussfully" : "failed");
}

bool VirtualPathManager::is_waypoint(point_2d &point) {
  for (auto &info : virtual_path_) {
    point_2d waypoint = info.second.point;
    if (is_same_position(point, waypoint)) {
      return true;
    }
  }
  return false;
}

uint32_t VirtualPathManager::get_waypoint_id(point_2d &point) {
  for (auto &info : virtual_path_) {
    point_2d waypoint = info.second.point;
    if (is_same_position(point, waypoint)) {
      return info.second.id;
    }
  }
  return 0;
}

uint32_t VirtualPathManager::get_nearby_waypoint(
  point_2d &current_point, point_2d &waypoint) {
  for (auto &info : virtual_path_) {
    point_2d p = info.second.point;
    double dist = compute_dist(current_point, p);
    if (dist < NEARBY_WAYPOINT_MAX_DIST) {
      waypoint.x = p.x;
      waypoint.y = p.y;
      waypoint.angle = p.angle;
      return info.second.id;
    }
  }
  return 0;
}

bool VirtualPathManager::is_same_position(point_2d &p1, point_2d &p2) {
  RCLCPP_DEBUG(logger_, "p1(%f,%f,%f), p2(%f,%f,%f)", p1.x, p1.y, p1.angle,
               p2.x, p2.y, p2.angle);
  if ((p1.x == p2.x) && (p1.y == p2.y)) {
    return true;
  }
  return false;
}

bool VirtualPathManager::within_range(point_2d &p1, point_2d &p2) {
  double dist = compute_dist(p1, p2);
  if (dist < 0.2) {
    return true;
  }
  RCLCPP_WARN(logger_,
              "p(%f,%f,%f) is not within the range of p(%f,%f,%f), dist=%f",
              p1.x, p1.y, p1.angle, p2.x, p2.y, p2.angle, dist);
  return false;
}

bool VirtualPathManager::generate_path(vector<uint32_t> &ids,
                                       vector<sub_path_info> &path) {
  vector<point_2d> waypoints;
  uint32_t len = ids.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p;
    get_waypoint(ids[i], p);
    waypoints.push_back(p);
  }

  return generate_path(waypoints, path);
}

bool VirtualPathManager::generate_path(vector<uint32_t> &ids,
                                       map<uint32_t, waypoint> &virtual_path,
                                       vector<sub_path_info> &path) {
  vector<point_2d> waypoints;
  uint32_t len = ids.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p;
    get_waypoint(ids[i], virtual_path, p);
    waypoints.push_back(p);
  }

  return generate_path(waypoints, path);
}

bool VirtualPathManager::generate_path(vector<point_2d> &waypoints,
                                       vector<sub_path_info> &path) {
  uint32_t len = waypoints.size();
  if (len < 2) {
    RCLCPP_ERROR(logger_,
                 "waypoint(len=%d) is invalid, generate follow path failed",
                 len);
    return false;
  }

  vector<point_2d> sub_path;
  sub_path_info info;
  point_2d p;
  p.x = waypoints[0].x;
  p.y = waypoints[0].y;
  p.angle = waypoints[0].angle;

  // push the start point
  sub_path.push_back(p);

  for (uint32_t i = 0; i < (len - 1); i++) {
    point_2d p1 = waypoints[i];
    point_2d p2 = waypoints[i + 1];
    compute_path(p1, p2, sub_path, VIRTUAL_PATH_MAX_INTERVAL_DIST);
    // push the last sub path after adding the end point
    if (i < (len - 2)) {
      info.index = i;
      info.path = sub_path;
      path.push_back(info);
      sub_path.clear();
    }
  }

  p.x = waypoints[len - 1].x;
  p.y = waypoints[len - 1].y;
  p.angle = waypoints[len - 1].angle;

  // push the end point
  sub_path.push_back(p);
  info.index = len - 2;
  info.path = sub_path;
  path.push_back(info);

  return true;
}

void VirtualPathManager::compute_path(point_2d &start, point_2d &end,
                                      vector<point_2d> &sub_path,
                                      double max_dist) {
  compute_count_ = 0;
  // confirm the angle of waypoints
  compute_angle(start, end);
  // compute the path of two waypoints
  vector<point_2d> tmp;
  tmp.push_back(start);
  tmp.push_back(end);
  double dist = compute_dist(start, end);
  if (dist >= max_dist) {
    compute_and_insert_point(tmp, max_dist);
  }

  // add points to follow path
  uint32_t len = tmp.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p;
    p.x = tmp[i].x;
    p.y = tmp[i].y;
    p.angle = tmp[i].angle;
    sub_path.push_back(p);
  }
}

void VirtualPathManager::compute_and_insert_point(vector<point_2d> &points,
                                                  double max_dist) {
  vector<point_2d> tmp;
  tmp.assign(points.begin(), points.end());
  compute_count_++;
  uint32_t len = tmp.size();
  for (uint32_t i = 0; i < (len - 1); i++) {
    point_2d start = tmp[i];
    point_2d end = tmp[i + 1];
    point_2d middle_point;
    compute_middle_point_and_angle(start, end, middle_point);
    uint32_t index = get_insert_index(points, end);
    if (index != 0) {
      insert_point(middle_point, points, index);
    } else {
      RCLCPP_ERROR(logger_, "Index is invalid, ignore.............");
      continue;
    }
  }

  print_path(points, false);

  // continue compute if the distance of two points is less than the value
  double dist = compute_dist(points[0], points[1]);
  if (compute_count_ > 100) {
    RCLCPP_INFO(logger_, "dist=%f, complete follow path calculation(%d)", dist,
                compute_count_);
    return;
  }
  if (dist >= max_dist) {
    RCLCPP_DEBUG(logger_, "dist=%f, continue...", dist);
    compute_and_insert_point(points, max_dist);
  } else {
    RCLCPP_INFO(logger_, "dist=%f, complete follow path calculation", dist);
  }
}

void VirtualPathManager::compute_middle_point_and_angle(point_2d &start,
                                                        point_2d &end,
                                                        point_2d &point) {
  point.x = (start.x + end.x) / 2;
  point.y = (start.y + end.y) / 2;
  double angle = get_angle_of_two_points(start, end);
  point.angle = angle;
  start.angle = angle;
  end.angle = angle;
}

void VirtualPathManager::compute_angle(point_2d &start, point_2d &end) {
  double angle = get_angle_of_two_points(start, end);
  start.angle = angle;
  end.angle = angle;
}

// insert point before the index
void VirtualPathManager::insert_point(point_2d &point, vector<point_2d> &points,
                                      uint32_t index) {
  points.insert(points.begin() + index, point);
}

double VirtualPathManager::compute_dist(point_2d &first_point,
                                        point_2d &second_point) {
  double delta_x = second_point.x - first_point.x;
  double delta_y = second_point.y - first_point.y;
  double dist = hypot(delta_x, delta_y);
  return dist;
}

double VirtualPathManager::get_angle_of_two_points(point_2d &first_point,
                                                   point_2d &second_point) {
  double target_angle;
  double val;
  double delta_x = second_point.x - first_point.x;
  double delta_y = second_point.y - first_point.y;

  double delta_xy = hypot(delta_x, delta_y);
  if (delta_xy != 0) {
    val = asin(delta_y / delta_xy);
  } else {
    val = M_PI_2;
  }
  if ((delta_x < 0) && (delta_y >= 0)) {
    // Quadrant 2
    target_angle = M_PI - val;
  } else if ((delta_x < 0) && (delta_y < 0)) {
    // Quadrant 3
    target_angle = -M_PI - val;
  } else {
    // Quadrant 1&4
    target_angle = val;
  }
  RCLCPP_DEBUG(logger_,
               "first_point(%f,%f), second_point(%f,%f),"
               " delta_x=%f, delta_y=%f, delta_xy=%f, angle=%f",
               first_point.x, first_point.y, second_point.x, second_point.y,
               delta_x, delta_y, delta_xy, target_angle);
  return target_angle;
}

uint32_t VirtualPathManager::get_new_waypoint_id() {
  uint32_t tmp[VIRTUAL_PATH_ID_MAX_INDEX + 1] = {0};
  for (auto &info : virtual_path_) {
    uint32_t id = info.first;
    tmp[id] = id;
  }
  for (uint32_t i = VIRTUAL_PATH_ID_START_INDEX; i <= VIRTUAL_PATH_ID_MAX_INDEX;
       i++) {
    if (tmp[i] == 0) {
      return i;
    }
  }
  return 0;
}

uint32_t VirtualPathManager::get_insert_index(vector<point_2d> &points,
                                              point_2d &point) {
  uint32_t len = points.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p = points[i];
    if (is_same_position(p, point)) {
      return i;
    }
  }
  return 0;
}

void VirtualPathManager::print_path(vector<sub_path_info> &path, bool print) {
  if (!print) {
    return;
  }

  uint32_t len = path.size();
  for (uint32_t i = 0; i < len; i++) {
    vector<point_2d> sub_path = path[i].path;
    uint32_t sub_len = sub_path.size();
    RCLCPP_INFO(logger_, "===sub path%d===", i);
    for (uint32_t j = 0; j < sub_len; j++) {
      RCLCPP_INFO(logger_, "p%d=(%f, %f, %f)", j, sub_path[j].x, sub_path[j].y,
                  sub_path[j].angle);
    }
  }
}

void VirtualPathManager::print_path(vector<point_2d> &path, bool print) {
  if (!print) {
    return;
  }
  RCLCPP_INFO(logger_, "point_2d===%d===", compute_count_);
  uint32_t len = path.size();
  for (uint32_t i = 0; i < len; i++) {
    RCLCPP_INFO(logger_, "p%d=(%f, %f, %f)", i, path[i].x, path[i].y,
                path[i].angle);
  }
}

void VirtualPathManager::print_virtual_navigation_path(vector<uint32_t> &wps,
                                                       bool print) {
  if (!print) {
    return;
  }

  uint32_t len = wps.size();
  string str = "";
  for (uint32_t i = 0; i < len; i++) {
    str.append(to_string(wps[i]));
    if (i != (len - 1)) {
      str.append(",");
    }
  }
  RCLCPP_INFO(logger_, "virtual nav path:%s", str.c_str());
}

void VirtualPathManager::find_waypoint(point_2d &point, waypoint &wp) {
  RCLCPP_INFO(logger_, "Find waypoint(%f,%f)", point.x, point.y);
  point_2d real_closest_point;
  uint32_t real_closest_start_wp_id = 0;
  uint32_t real_closest_end_wp_id = 0;

  for (auto &info : virtual_path_) {
    point_2d p = info.second.point;
    if (is_same_position(point, p)) {
      copy_waypoint(info.second, wp);
      RCLCPP_INFO(
          logger_,
          "Current position is a waypoint(id=%d,is_target=%d,point=%f,%f,%f)",
          wp.id, wp.is_target, wp.point.x, wp.point.y, wp.point.angle);
      return;
    }

    RCLCPP_INFO(logger_, "Finding the same waypoint(id=%d)", info.second.id);
  }

  for (auto &info : virtual_path_) {
    point_2d p = info.second.point;
    if (within_range(point, p)) {
      copy_waypoint(info.second, wp);
      RCLCPP_INFO(
          logger_,
          "Current position is a waypoint(id=%d,is_target=%d,point=%f,%f,%f)",
          wp.id, wp.is_target, wp.point.x, wp.point.y, wp.point.angle);
      return;
    }

    RCLCPP_INFO(logger_, "Finding nearby waypoint(id=%d)", info.second.id);

    vector<uint32_t> adjacent_waypoints = info.second.adjacent_waypoints;
    point_2d closest_point;
    uint32_t start_id = info.second.id;
    uint32_t len = adjacent_waypoints.size();
    for (uint32_t i = 0; i < len; i++) {
      uint32_t end_id = adjacent_waypoints[i];
      get_closest_point(point, p, end_id, closest_point);

      if (compute_dist(point, real_closest_point) >
          compute_dist(point, closest_point)) {
        real_closest_point.x = closest_point.x;
        real_closest_point.y = closest_point.y;
        real_closest_point.angle = closest_point.angle;
        real_closest_start_wp_id = start_id;
        real_closest_end_wp_id = end_id;
      }
    }
  }

  // the cloest point is a waypoint
  if (is_waypoint(real_closest_point)) {
    uint32_t id = get_waypoint_id(real_closest_point);
    auto info_ptr = virtual_path_.find(id);
    if (info_ptr == virtual_path_.end()) {
      RCLCPP_ERROR(logger_, "Closest point(%f,%f,%f) is not a waypoint(id=%d)",
                   real_closest_point.x, real_closest_point.y,
                   real_closest_point.angle, id);
      return;
    }
    copy_waypoint(info_ptr->second, wp);
    RCLCPP_INFO(logger_, "Find closest point(%f,%f,%f) is a waypoint(id=%d)",
                wp.point.x, wp.point.y, wp.point.angle, wp.id);
    return;
  }

  wp.id = get_new_waypoint_id();
  wp.is_target = false;
  wp.point.x = real_closest_point.x;
  wp.point.y = real_closest_point.y;
  wp.point.angle = real_closest_point.angle;
  wp.adjacent_waypoints.push_back(real_closest_start_wp_id);
  wp.adjacent_waypoints.push_back(real_closest_end_wp_id);

  RCLCPP_INFO(logger_,
              "Find new waypoint(id=%d,point=%f,%f,%f,adjacent_wp=%d,%d)",
              wp.id, wp.point.x, wp.point.y, wp.point.angle,
              real_closest_start_wp_id, real_closest_end_wp_id);
}

void VirtualPathManager::add_waypoint_for_navigation(
    waypoint &start_waypoint, map<uint32_t, waypoint> &virtual_path) {
  copy(virtual_path_.begin(), virtual_path_.end(),
       inserter(virtual_path, virtual_path.begin()));
  virtual_path.emplace(start_waypoint.id, std::move(start_waypoint));
}

void VirtualPathManager::find_virtual_navigation_path(
    waypoint &start_waypoint, waypoint &end_waypoint,
    map<uint32_t, waypoint> &virtual_path, vector<sub_path_info> &path) {
  const uint32_t start_id = get_waypoint_id(start_waypoint.point, virtual_path);
  const uint32_t end_id = get_waypoint_id(end_waypoint.point, virtual_path);

  // initialize matrix
  const uint32_t waypoint_count = get_waypoint_max_id(virtual_path);
  double dist[waypoint_count + 1][waypoint_count + 1] = {0.0};
  for (uint32_t i = 1; i <= waypoint_count; i++) {
    for (uint32_t j = 1; j <= waypoint_count; j++) {
      if (is_adjacent(i, j, virtual_path)) {
        point_2d pi = virtual_path.at(i).point;
        point_2d pj = virtual_path.at(j).point;
        dist[i][j] = compute_dist(pi, pj);
      } else {
        dist[i][j] = VIRTUAL_PATH_DISTANCE_MAX;
      }
    }
    dist[i][i] = 0;
  }

  for (uint32_t i = 1; i <= waypoint_count; i++) {
    for (uint32_t j = 1; j <= waypoint_count; j++) {
      RCLCPP_INFO(logger_, "src:%d-->%d, dist=%lf", i, j, dist[i][j]);
    }
  }

  // find the shortest path
  shortest_dist_ = VIRTUAL_PATH_DISTANCE_MAX;
  end_waypoint_id_ = end_id;
  waypoint_count_ = waypoint_count;
  waypoint_mark_ = new char[waypoint_count + 1];
  memset(waypoint_mark_, 0, waypoint_count + 1);
  navigation_waypoint_ids_.clear();
  dist_ = (double *)dist;
  // mark the start point
  waypoint_mark_[start_id] = 1;
  vector<uint32_t> start_path;
  start_path.push_back(start_id);
  deep_first_search(start_id, 0, start_path);

  print_virtual_navigation_path(navigation_waypoint_ids_, true);

  bool res = generate_path(navigation_waypoint_ids_, virtual_path, path);
  if (res) {
    RCLCPP_INFO(logger_, "Find virtual navigation path success");
  } else {
    RCLCPP_ERROR(logger_, "Find virtual navigation path failed");
  }
  print_path(path, true);
  delete[] waypoint_mark_;
}

void VirtualPathManager::get_virtual_navigation_path(
    waypoint &start_waypoint, waypoint &end_waypoint,
    std::map<uint32_t, waypoint> &virtual_path,
    std::vector<sub_path_info> &path, std::vector<uint32_t> &list) {
  const uint32_t start_id = get_waypoint_id(start_waypoint.point, virtual_path);
  const uint32_t end_id = get_waypoint_id(end_waypoint.point, virtual_path);

  // initialize matrix
  const uint32_t waypoint_count = get_waypoint_max_id(virtual_path);
  double dist[waypoint_count + 1][waypoint_count + 1] = {0.0};
  for (uint32_t i = 1; i <= waypoint_count; i++) {
    for (uint32_t j = 1; j <= waypoint_count; j++) {
      if (is_adjacent(i, j, virtual_path)) {
        point_2d pi = virtual_path.at(i).point;
        point_2d pj = virtual_path.at(j).point;
        dist[i][j] = compute_dist(pi, pj);
      } else {
        dist[i][j] = VIRTUAL_PATH_DISTANCE_MAX;
      }
    }
    dist[i][i] = 0;
  }

  for (uint32_t i = 1; i <= waypoint_count; i++) {
    for (uint32_t j = 1; j <= waypoint_count; j++) {
      RCLCPP_INFO(logger_, "src:%d-->%d, dist=%lf", i, j, dist[i][j]);
    }
  }

  // find the shortest path
  shortest_dist_ = VIRTUAL_PATH_DISTANCE_MAX;
  end_waypoint_id_ = end_id;
  waypoint_count_ = waypoint_count;
  waypoint_mark_ = new char[waypoint_count + 1];
  memset(waypoint_mark_, 0, waypoint_count + 1);
  navigation_waypoint_ids_.clear();
  dist_ = (double *)dist;
  // mark the start point
  waypoint_mark_[start_id] = 1;
  vector<uint32_t> start_path;
  start_path.push_back(start_id);
  deep_first_search(start_id, 0, start_path);

  print_virtual_navigation_path(navigation_waypoint_ids_, true);
  list.assign(navigation_waypoint_ids_.begin(), navigation_waypoint_ids_.end());

  bool res = generate_path(navigation_waypoint_ids_, virtual_path, path);
  if (res) {
    RCLCPP_INFO(logger_, "Get virtual navigation path success");
  } else {
    RCLCPP_ERROR(logger_, "Get virtual navigation path failed");
  }
  print_path(path, false);
  delete[] waypoint_mark_;
}

void VirtualPathManager::copy_waypoint(waypoint &wp1, waypoint &wp2) {
  wp2.id = wp1.id;
  wp2.is_target = wp1.is_target;
  wp2.point.x = wp1.point.x;
  wp2.point.y = wp1.point.y;
  wp2.point.angle = wp1.point.angle;
  wp2.adjacent_waypoints.assign(wp1.adjacent_waypoints.begin(),
                                wp1.adjacent_waypoints.end());
}

void VirtualPathManager::get_closest_point(point_2d &point, point_2d &wp1,
                                           uint32_t wp2_id,
                                           point_2d &closest_point) {
  vector<point_2d> wps;
  vector<sub_path_info> path;
  point_2d wp2;
  get_waypoint(wp2_id, wp2);
  wps.push_back(wp1);
  wps.push_back(wp2);
  bool res = generate_path(wps, path);
  if (!res) {
    RCLCPP_ERROR(logger_, "Generate path failed");
    return;
  }

  uint32_t len = path.size();
  if (len != 1) {
    RCLCPP_ERROR(logger_, "Generate path failed, len=%d", len);
    return;
  }

  vector<point_2d> points = path[0].path;
  len = points.size();
  double shortest_dist = 0;
  point_2d tmp;
  for (uint32_t i = 0; i < len; i++) {
    double dist = compute_dist(point, points[i]);
    if (shortest_dist == 0) {
      shortest_dist = dist;
      tmp = points[i];
    } else if (shortest_dist > dist) {
      shortest_dist = dist;
      tmp = points[i];
    }
  }

  closest_point.x = tmp.x;
  closest_point.y = tmp.y;
  closest_point.angle = tmp.angle;
  RCLCPP_INFO(logger_, "The shortest point is (%f, %f), dist=%f",
              closest_point.x, closest_point.y, shortest_dist);
}

bool VirtualPathManager::is_adjacent(uint32_t i, uint32_t j,
                                     map<uint32_t, waypoint> &virtual_path) {
  const uint32_t waypoint_count = virtual_path.size();
  RCLCPP_INFO(logger_, "i=%d,j=%d,size=%d", i, j, waypoint_count);
  if (!is_waypoint_id(i)) {
    RCLCPP_INFO(logger_, "no waypoint, i=%d,j=%d,size=%d", i, j,
                waypoint_count);
    return false;
  }
  vector<uint32_t> adjacent_waypoints = virtual_path.at(i).adjacent_waypoints;
  auto iter = find(adjacent_waypoints.begin(), adjacent_waypoints.end(), j);
  if (iter != adjacent_waypoints.end()) {
    return true;
  } else {
    return false;
  }
}

uint32_t
VirtualPathManager::get_waypoint_id(point_2d &point,
                                    map<uint32_t, waypoint> &virtual_path) {
  for (auto &info : virtual_path) {
    point_2d waypoint = info.second.point;
    if (is_same_position(point, waypoint)) {
      return info.second.id;
    }
  }
  return 0;
}

void VirtualPathManager::deep_first_search(uint32_t current_id, double dist,
                                           vector<uint32_t> &path) {
  RCLCPP_DEBUG(logger_, "deep_first_search, id=%d, dist=%f, shortest_dist=%f",
               current_id, dist, shortest_dist_);
  print_virtual_navigation_path(path, false);
  // current distance is larger than the previous shortest path
  // so it is not the short
  if (shortest_dist_ < dist) {
    return;
  }

  // arrvie the end id
  if (current_id == end_waypoint_id_) {
    // Although reaching the end point, ignore it unless there are
    // fewer paths than before
    if (shortest_dist_ > dist) {
      shortest_dist_ = dist;
      navigation_waypoint_ids_.assign(path.begin(), path.end());
      print_virtual_navigation_path(navigation_waypoint_ids_, false);
      return;
    }
  }
  for (uint32_t i = 1; i <= waypoint_count_; i++) {
    RCLCPP_DEBUG(logger_,
                 "mark=%d,current_id=%u,waypoint_count_=%d,i=%d,val=%f",
                 waypoint_mark_[i], current_id, waypoint_count_, i,
                 *(dist_ + current_id * (waypoint_count_ + 1) + i));
    if ((waypoint_mark_[i] == 0) &&
        (*(dist_ + current_id * (waypoint_count_ + 1) + i) !=
         VIRTUAL_PATH_DISTANCE_MAX) &&
        (*(dist_ + current_id * (waypoint_count_ + 1) + i) != 0)) {
      waypoint_mark_[i] = 1;
      vector<uint32_t> tmp;
      tmp.assign(path.begin(), path.end());
      tmp.push_back(i);
      double current_dist =
          dist + *(dist_ + current_id * (waypoint_count_ + 1) + i);
      deep_first_search(i, current_dist, tmp);
      waypoint_mark_[i] = 0;
    }
  }
}

void VirtualPathManager::print_virtual_path() {
  for (auto &info : virtual_path_) {
    point_2d waypoint = info.second.point;
    uint32_t id = info.second.id;
    bool target = info.second.is_target;
    vector<uint32_t> adjacent_waypoints = info.second.adjacent_waypoints;
    uint32_t len = adjacent_waypoints.size();
    string str = "";
    for (uint32_t i = 0; i < len; i++) {
      uint32_t id = adjacent_waypoints[i];
      str.append(to_string(id));
      str.append(",");
    }
    RCLCPP_INFO(
        logger_,
        "Virtual "
        "path,id=%d,target=%d,waypoint(%f,%f,%f),len=%d,adjacent_id(%s)",
        id, target, waypoint.x, waypoint.y, waypoint.angle, len, str.c_str());
  }
}

void VirtualPathManager::print_array() {
  for (uint32_t i = 1; i <= waypoint_count_; i++) {
    for (uint32_t j = 1; j <= waypoint_count_; j++) {
      double val = *(dist_ + i * (waypoint_count_ + 1) + j);
      RCLCPP_INFO(logger_, "%d-->%d, dist=%lf", i, j, val);
    }
  }
}

bool VirtualPathManager::is_waypoint_id(uint32_t id) {
  for (auto &info : virtual_path_) {
    if (info.second.id == id) {
      return true;
    }
  }
  return false;
}

bool VirtualPathManager::is_nearby_obstacle(point_2d &point) {
  nav_msgs::msg::OccupancyGrid map = cost_map_generator_->getCostmap();
  double resolution = map.info.resolution;
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;

  uint32_t map_size = map.data.size();
  RCLCPP_INFO(logger_, "get_cost_map map size: %ld, w=%d, h=%d", map_size,
              width, height);

  point_2d p;
  p.x = point.x;
  p.y = point.y;
  p.angle = point.angle;
  convert_2d_point_from_world_map_to_cost_map(p, origin_x, origin_y);

  uint32_t cell_x, cell_y;
  bool res =
      get_cell_index(p.x, p.y, width, height, resolution, cell_x, cell_y);

  if (!res) {
    RCLCPP_INFO(logger_, "point is invalid");
    return true;
  }

  uint32_t count = 0;
  double shortest_distance = map_size;
  uint32_t obstacle_x, obstacle_y;
  for (uint32_t j = 0; j < height; j++) {
    for (uint32_t i = 0; i < width; i++) {
      uint32_t index = j * width + i;
      if (index > map_size) {
        continue;
      }

      int8_t data = map.data[index];
      if (is_obstacle(data)) {
        double tmp = compute_cell_distance(i, j, cell_x, cell_y, resolution);
        RCLCPP_DEBUG(
            logger_,
            "The distance is %.2f from waypoint(%d, %d) to obstacle(%d, %d)",
            tmp, cell_x, cell_y, i, j);
        if (tmp < shortest_distance) {
          shortest_distance = tmp;
          obstacle_x = i;
          obstacle_y = j;
        }
      }
    }
  }

  if (shortest_distance <= DISTANCE_WAYPOINT_TO_OBSTACLE) {
    RCLCPP_INFO(
        logger_,
        "waypoint(%d, %d) is near obstacle(%d, %d), shortest_distance=%.2f",
        cell_x, cell_y, obstacle_x, obstacle_y, shortest_distance);
    return true;
  }
  RCLCPP_INFO(logger_,
              "waypoint(%d, %d) is not near obstacle, shortest_distance=%.2f",
              cell_x, cell_y, shortest_distance);
  return false;
}

void VirtualPathManager::convert_2d_point_from_world_map_to_cost_map(
    point_2d &point, double origin_x, double origin_y) {
  double x = point.x;
  double y = point.y;

  // transfor point from world map to cost map
  point.x = x - origin_x;
  point.y = y - origin_y;

  RCLCPP_DEBUG(logger_, "Convert to position(%lf, %lf, %lf) on image map",
               point.x, point.y, point.angle);
}

bool VirtualPathManager::get_cell_index(double px, double py, uint32_t width,
                                        uint32_t height, double resolution,
                                        uint32_t &cell_x, uint32_t &cell_y) {
  if ((px < 0) || (py < 0)) {
    return true;
  }

  cell_x = (uint32_t)(px / resolution);
  cell_y = (uint32_t)(py / resolution);

  if ((cell_x < width) && (cell_y < height)) {
    RCLCPP_INFO(logger_, "get_cell_index(%d, %d)", cell_x, cell_y);
    return true;
  }
  return false;
}

bool VirtualPathManager::is_obstacle(const int8_t value) {
  if (value >= COSTMAP_OBSTACLE) {
    return true;
  } else {
    return false;
  }
}

double VirtualPathManager::compute_cell_distance(uint32_t cell_x1,
                                                 uint32_t cell_y1,
                                                 uint32_t cell_x2,
                                                 uint32_t cell_y2,
                                                 double resolution) {
  double x1 = cell_x1 * resolution;
  double y1 = cell_y1 * resolution;
  double x2 = cell_x2 * resolution;
  double y2 = cell_y2 * resolution;
  return hypot(x1 - x2, y1 - y2);
}

bool VirtualPathManager::is_path_nearby_obstacle(uint32_t start_id,
                                                 uint32_t end_id) {
  point_2d start;
  bool result = get_waypoint(start_id, start);
  if (!result) {
    RCLCPP_INFO(logger_, "Get virtual path failed from the waypoints because "
                         "start is not waypoint");
    return true;
  }
  point_2d end;
  result = get_waypoint(end_id, end);
  if (!result) {
    RCLCPP_INFO(logger_, "Get virtual path failed from the waypoints because "
                         "end is not waypoint");
    return true;
  }

  vector<point_2d> path;
  compute_follow_path(start, end, path);
  RCLCPP_INFO(logger_, "Get path(size=%d) from the waypoints", path.size());

  for (uint32_t i = 0; i < path.size(); i++) {
    point_2d p = path[i];
    if (is_nearby_obstacle(p)) {
      RCLCPP_INFO(logger_, "virtual path(point=%.2f, %.2f) is nearby obstacle",
                  p.x, p.y);
      return true;
    }
  }

  RCLCPP_INFO(logger_, "virtual path is not nearby obstacle");
  return false;
}

void VirtualPathManager::compute_follow_path(point_2d &start_point,
                                             point_2d &end_point,
                                             vector<point_2d> &path) {
  compute_path(start_point, end_point, path, VIRTUAL_PATH_MAX_INTERVAL_DIST);
}

bool VirtualPathManager::is_within_obstacle(point_2d &point) {
  nav_msgs::msg::OccupancyGrid map = cost_map_generator_->getCostmap();
  double resolution = map.info.resolution;
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;

  uint32_t map_size = map.data.size();
  RCLCPP_DEBUG(logger_, "get_cost_map map size: %ld", map_size);

  point_2d p;
  p.x = point.x;
  p.y = point.y;
  p.angle = point.angle;
  convert_2d_point_from_world_map_to_cost_map(p, origin_x, origin_y);

  uint32_t cell_x, cell_y;
  bool res =
      get_cell_index(p.x, p.y, width, height, resolution, cell_x, cell_y);

  if (!res) {
    RCLCPP_INFO(logger_, "point is invalid");
    return true;
  }

  uint32_t index = cell_y * width + cell_x;
  if (index > map_size) {
    RCLCPP_INFO(logger_, "point is out of map, index=%d", index);
    return true;
  }

  int8_t data = map.data[index];
  if (is_obstacle(data)) {
    RCLCPP_INFO(logger_, "waypoint(%d, %d) is within obstacle(%d,%d)", cell_x, cell_y,
                index, data);
    return true;
  }
  RCLCPP_INFO(logger_, "waypoint(%d, %d) is not within obstacle(%d,%d)", cell_x, cell_y,
                index, data);
  return false;
}

bool VirtualPathManager::map_exist() {
  nav_msgs::msg::OccupancyGrid map = cost_map_generator_->getCostmap();
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  if ((width == 0) || (height == 0)) {
    return false;
  }
  return true;
}

bool VirtualPathManager::is_unknown_cell(point_2d &point) {
  nav_msgs::msg::OccupancyGrid map = cost_map_generator_->getCostmap();
  double resolution = map.info.resolution;
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;

  uint32_t map_size = map.data.size();
  RCLCPP_DEBUG(logger_, "get_cost_map map size: %ld", map_size);

  point_2d p;
  p.x = point.x;
  p.y = point.y;
  p.angle = point.angle;
  convert_2d_point_from_world_map_to_cost_map(p, origin_x, origin_y);

  uint32_t cell_x, cell_y;
  bool res =
      get_cell_index(p.x, p.y, width, height, resolution, cell_x, cell_y);

  if (!res) {
    RCLCPP_INFO(logger_, "point is invalid");
    return true;
  }

  uint32_t index = cell_y * width + cell_x;
  if (index > map_size) {
    RCLCPP_INFO(logger_, "point is out of map, index=%d", index);
    return true;
  }

  int8_t data = map.data[index];
  if (is_unknown(data)) {
    RCLCPP_INFO(logger_, "waypoint(%d, %d) is unknown(%d,%d)", cell_x, cell_y,
                index, data);
    return true;
  }
  RCLCPP_INFO(logger_, "waypoint(%d, %d) is not unknown(%d,%d)", cell_x, cell_y,
                index, data);
  return false;
}

bool VirtualPathManager::is_unknown(const int8_t value) {
  if (value == COSTMAP_UNKNOWN) {
    return true;
  } else {
    return false;
  }
}

bool VirtualPathManager::near_waypoint(point_2d &point) {
  for (auto &info : virtual_path_) {
    point_2d p = info.second.point;
    if (within_range(point, p)) {
      RCLCPP_INFO(logger_,
                  "Current position is nearby a waypoint(id=%d,point=%f,%f,%f)",
                  info.second.id, info.second.point.x, info.second.point.y,
                  info.second.point.angle);
      return true;
    }
  }
  return false;
}

uint32_t VirtualPathManager::get_waypoint_max_id(
    std::map<uint32_t, waypoint> &virtual_path) {
  uint32_t max_id = 0;
  for (auto &info : virtual_path) {
    uint32_t id = info.second.id;
    if (id > max_id) {
      max_id = id;
    }
  }
  return max_id;
}
} // namespace navigation_manager
} // namespace qrb
