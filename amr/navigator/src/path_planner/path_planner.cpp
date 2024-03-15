/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/path_planner.hpp"

#include <pthread.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include "tf2/transform_datatypes.h"

#include <iostream>

namespace navigator
{
PathPlanner::PathPlanner(char* thread_name,
                         std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                         std::shared_ptr<LocalPathPlanner>& local_path_planner,
                         std::shared_ptr<MannualMarker>& manual_marker,
                         std::shared_ptr<NavPlanner>& algorithm,
                         std::shared_ptr<PathPublisher>& pub,
                         std::shared_ptr<CostMap2DROS>& cost_map_generator)
  : thread_name(thread_name)
  , narrow_path_planner_(narrow_path_planner)
  , local_path_planner_(local_path_planner)
  , manual_marker_(manual_marker)
  , algorithm_(algorithm)
  , pub_(pub)
  , cost_map_generator_(cost_map_generator)
  , update_type_(UPDATE_TYPE_TIMER)
{
  init_tf();
}

PathPlanner::~PathPlanner()
{
  destroy_path_planner_thread();
  destroy_timer();
  stop_navigation();
}

void PathPlanner::stop_navigation()
{
  if (executing_path_is_p2p_) {
    RCLCPP_INFO(logger_, "stop p2p navigation");
    local_path_planner_->stop_p2p_path_navigation();
  } else {
    RCLCPP_INFO(logger_, "stop narrow navigation");
    narrow_path_planner_->stop_navigation();
    narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
  }
}

void PathPlanner::set_update_type(int type)
{
  update_type_ = type;
}

bool PathPlanner::update_current_pose(Pose& pose)
{
  RCLCPP_DEBUG(logger_, "update current pose");
  point_2d current_point;
  convert_pose_to_2d_point(pose, current_point);
  update_current_point(current_point);

  narrow_path_planner_->update_current_point(current_point_);
  local_path_planner_->update_current_point(current_point_);
  RCLCPP_DEBUG(logger_, "final point x: %f, y: %f", final_point_.x,
              final_point_.y);
  bool result = arrive_final_target_point_scope(current_point_, final_point_);
  if (result) {
    return true;
  }
  return false;
}

void PathPlanner::destroy_path_planner_thread()
{
  RCLCPP_INFO(logger_, "destroy path planner thread");
  thread_running_ = false;
  notify_current_path_navigation_completed();
  if (thread_path_navigation_ && thread_path_navigation_->joinable()) {
    thread_path_navigation_->join();
    thread_path_navigation_ = nullptr;
  }
}

std::vector<point_2d> PathPlanner::get_navigation_global_path(point_2d& start_point,
                                                              point_2d& end_point)
{
  map_update_to_algorithm();
  point_2d tmp_start_point;
  tmp_start_point.x = start_point.x;
  tmp_start_point.y = start_point.y;
  tmp_start_point.angle = start_point.angle;
  point_2d tmp_end_point;
  tmp_end_point.x = end_point.x;
  tmp_end_point.y = end_point.y;
  tmp_end_point.angle = end_point.angle;
  convert_2d_point_from_world_map_to_cost_map(tmp_start_point);
  convert_2d_point_from_world_map_to_cost_map(tmp_end_point);
  std::vector<point_2d> point_list = algorithm_->create_plan(tmp_start_point, tmp_end_point);
  std::vector<point_2d> tmp_point_list;
  tmp_point_list.reserve(point_list.size());
  // transfor point from global cost map to world map
  for (point_2d point: point_list) {
    point.x = point.x + origin_x;
    point.y = point.y + origin_y;
    tmp_point_list.push_back(point);
  }

  RCLCPP_DEBUG(logger_, "publish global path, size=%d", tmp_point_list.size());
  //TODO: origin point may be not used, fix it later
  pub_->publish_global_path(tmp_point_list, origin_x, origin_y);
  return tmp_point_list;
}

void PathPlanner::publish_follow_path(std::vector<point_2d>& path)
{
  double x,y;
  pub_->publish_global_path(path, x, y);
}

void PathPlanner::map_update_to_algorithm()
{
  RCLCPP_INFO(logger_, "get_cost_map finish");
  auto global_costmap = cost_map_generator_->getCostmap();
  //TODO: debug code
  //save_global_map(global_costmap);
  origin_x = global_costmap.info.origin.position.x;
  origin_y = global_costmap.info.origin.position.y;
  RCLCPP_INFO(logger_, "convert costmap finish");
  algorithm_->update_global_map(global_costmap);

  std::vector<narrow_info> narrow_infos;
  std::map<uint8_t, narrow_info> infos = manual_marker_->get_marked_narrow_info_list();

  RCLCPP_INFO(logger_, "get_marked_narrow_info_list size: %d",
              infos.size());
  for (const auto& it : infos) {
    narrow_info info;
    narrow_info src_info = it.second;
    deep_copy(src_info, info);
    convert_2d_point_from_world_map_to_cost_map(info);
    narrow_infos.push_back(info);
  }
  algorithm_->update_narrow_area(narrow_infos);
}

void PathPlanner::path_classification(std::vector<point_2d>& point_list,
                                      std::vector<std::vector<point_2d>>& path_list)
{
  std::vector<point_2d> p2p_path_list;
  std::vector<point_2d> narrow_path_list;
  bool already_add_narrow_path = false;
  bool first_narrow_point = false;
  std::vector<point_2d> marker_points;
  point_2d last_point;

  for (auto point : point_list) {
    last_point = point;
    uint8_t area_id = manual_marker_->is_point_in_narrow_area(point);
    // add point out of narrow to p2p path
    if (area_id == 0) {
      RCLCPP_DEBUG(logger_, "point(%.2f,%.2f) is added p2p path", point.x, point.y);
      p2p_path_list.push_back(point);
      already_add_narrow_path = false;
      first_narrow_point = false;
      continue;
    }

    // confirm which is start point or end point of narrow area
    if (!first_narrow_point) {
      marker_points = manual_marker_->get_marked_point_list(area_id);
      uint32_t len = marker_points.size();
      if (len < 2) {
        RCLCPP_ERROR(logger_, "narrow_area invalid size: %d", len);
        return;
      } else {
        RCLCPP_INFO(logger_, "narrow_area size: %d", len);
      }

      double distance_point1 = point_distance(point, marker_points.at(0));
      double distance_point2 = point_distance(point, marker_points.at(marker_points.size() - 1));
      RCLCPP_INFO(logger_, "distance_point1: %f, distance_point2: %f",
                  distance_point1, distance_point2);
      // the shorter distance to the marked points is the start point of narrow path
      if (distance_point1 > distance_point2) {
        RCLCPP_INFO(logger_, "Switch the points of narrow area");
        reverse(marker_points.begin(), marker_points.end());
      }
      first_narrow_point = true;
    }

    if (!already_add_narrow_path) {
      // get the marked points of narrow area
      point_2d start_point = marker_points.at(0);
      point_2d end_point = marker_points.at(marker_points.size() - 1);

      double distance_2_start_point = point_distance(point, start_point);
      double distance_2_end_point = point_distance(point, end_point);
      // confirm the current point is the scope of start point of narrow area
      if (distance_2_start_point < distance_2_end_point) {
        RCLCPP_INFO(logger_, "point(%.2f,%.2f) is added p2p path", point.x, point.y);
        p2p_path_list.push_back(point);
        continue;
      }
      // add p2p path to list
      path_list.push_back(p2p_path_list);
      p2p_path_list.clear();

      // add the marked points to narrow path
      // when current point is the first point after narrow path
      RCLCPP_INFO(logger_, "======p2p path to narrow path=====");
      narrow_path_list.push_back(start_point);
      RCLCPP_INFO(logger_, "point(%.2f,%.2f) is added narrow path", start_point.x, start_point.y);
      narrow_path_list.push_back(end_point);
      RCLCPP_INFO(logger_, "point(%.2f,%.2f) is added narrow path", end_point.x, end_point.y);
      // add narrow path to list
      path_list.push_back(narrow_path_list);
      narrow_path_list.clear();
      already_add_narrow_path = true;
      RCLCPP_INFO(logger_, "======narrow path to p2p path======");
    }
    // push the other points in narrow area
    RCLCPP_INFO(logger_, "point(%.2f,%.2f) is added p2p path", point.x, point.y);
    p2p_path_list.push_back(point);
  }

  // add p2p path to list
  if (!p2p_path_list.empty()) {
    path_list.push_back(p2p_path_list);
    p2p_path_list.clear();
  }
}

int PathPlanner::get_update_type()
{
  return update_type_;
}

void PathPlanner::update_current_point(const point_2d point)
{
  current_point_.x = point.x;
  current_point_.y = point.y;
  current_point_.angle = point.angle;
}

void PathPlanner::notify_current_path_navigation_completed()
{
  execution_cv_.notify_one();
}

void PathPlanner::wait_for_current_path_navigation_finished()
{
  std::unique_lock<std::mutex> lck(execution_mtx_);
  execution_cv_.wait(lck);
}

void PathPlanner::acquire_ondemand_lock()
{
  ondemand_mtx_.lock();
}

void PathPlanner::release_ondemand_lock()
{
  ondemand_mtx_.unlock();
}

void PathPlanner::convert_pose_to_2d_point(Pose pose, point_2d& point)
{
  point.x = pose.pose.position.x;
  point.y = pose.pose.position.y;
  tf2::Quaternion quat(pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
                       pose.pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3 m(quat);
  m.getRPY(roll, pitch, yaw);
  //dwa uses radians
  point.angle = yaw;

  RCLCPP_DEBUG(logger_, "Convert pose to position(%lf, %lf, %lf) on world map", point.x, point.y, point.angle);
}

void PathPlanner::convert_2d_point_from_world_map_to_cost_map(point_2d& point)
{
  double x = point.x;
  double y = point.y;

  // transfor point from world map to global cost map
  point.x = x - origin_x;
  point.y = y - origin_y;

  RCLCPP_DEBUG(logger_, "Convert to position(%lf, %lf, %lf) on image map", point.x, point.y, point.angle);
}

void PathPlanner::convert_2d_point_from_world_map_to_cost_map(narrow_info& info)
{
  point_2d p;

  p.x = info.marked_point1->x;
  p.y = info.marked_point1->y;
  convert_2d_point_from_world_map_to_cost_map(p);
  info.marked_point1->x = p.x;
  info.marked_point1->y = p.y;

  p.x = info.marked_point2->x;
  p.y = info.marked_point2->y;
  convert_2d_point_from_world_map_to_cost_map(p);
  info.marked_point2->x = p.x;
  info.marked_point2->y = p.y;

  p.x = info.area.point1_x;
  p.y = info.area.point1_y;
  convert_2d_point_from_world_map_to_cost_map(p);
  info.area.point1_x = p.x;
  info.area.point1_y = p.y;

  p.x = info.area.point2_x;
  p.y = info.area.point2_y;
  convert_2d_point_from_world_map_to_cost_map(p);
  info.area.point2_x = p.x;
  info.area.point2_y = p.y;

  p.x = info.area.point3_x;
  p.y = info.area.point3_y;
  convert_2d_point_from_world_map_to_cost_map(p);
  info.area.point3_x = p.x;
  info.area.point3_y = p.y;

  p.x = info.area.point4_x;
  p.y = info.area.point4_y;
  convert_2d_point_from_world_map_to_cost_map(p);
  info.area.point4_x = p.x;
  info.area.point4_y = p.y;
}

void PathPlanner::deep_copy(narrow_info& src, narrow_info& des)
{
  des.id = src.id;

  point_2d p;
  p.x = src.marked_point1->x;
  p.y = src.marked_point1->y;
  p.angle = src.marked_point1->angle;
  des.marked_point1 = std::make_shared<point_2d>(p);

  p.x = src.marked_point2->x;
  p.y = src.marked_point2->y;
  p.angle = src.marked_point2->angle;
  des.marked_point2 = std::make_shared<point_2d>(p);

  des.area.point1_x = src.area.point1_x;
  des.area.point1_y = src.area.point1_y;
  des.area.point2_x = src.area.point2_x;
  des.area.point2_y = src.area.point2_y;
  des.area.point3_x = src.area.point3_x;
  des.area.point3_y = src.area.point3_y;
  des.area.point4_x = src.area.point4_x;
  des.area.point4_y = src.area.point4_y;
}

bool PathPlanner::is_out_of_path_range(point_2d& current_point, std::vector<point_2d>& current_path,
                                       int& next_point_index)
{
  RCLCPP_DEBUG(logger_, "is out of path range invoke!");
  RCLCPP_INFO(logger_, "current point x: %f, y: %f",
    current_point.x, current_point.y);
  double distance = -1;
  double temp_distance;
  auto size = current_path.size();
  for (std::size_t i = 0; i < size; i++) {
    if (i < size - 1 &&
        ((current_point.x >= current_path.at(i).x && current_point.x < current_path.at(i + 1).x) ||
         (current_point.x < current_path.at(i).x && current_point.x >= current_path.at(i + 1).x) ||
         (current_point.y >= current_path.at(i).y && current_point.y < current_path.at(i + 1).y) ||
         (current_point.y < current_path.at(i).y && current_point.y >= current_path.at(i + 1).y))) {
      //当前点在这个十字范围内
      RCLCPP_DEBUG(logger_, "zy temp point x: %f, y: %f",
        current_path.at(i).x, current_path.at(i).y);
      temp_distance = point_distance(current_path.at(i), current_point);
      if (distance < 0 || temp_distance < distance) {
        distance = temp_distance;
        next_point_index = i + 1;
      }
      temp_distance = point_distance(current_path.at(i + 1), current_point);
      if (distance < 0 || temp_distance < distance) {
        distance = temp_distance;
        next_point_index = i + 2;
      }
      continue;
    }
    if (i < size - 1 && i > 0) {
      continue;
    }
    RCLCPP_DEBUG(logger_, "temp point x: %f, y: %f",
      current_path.at(i).x, current_path.at(i).y);
    temp_distance = point_distance(current_path.at(i), current_point);
    if (distance < 0 || temp_distance < distance) {
      distance = temp_distance;
      next_point_index = i;
    }
  }
  RCLCPP_DEBUG(logger_, "path range distance: %f", distance);
  return distance >= PATH_DISTANCE_TOLERANCE;
}

double PathPlanner::point_distance(point_2d start_point, point_2d end_point)
{
  return hypot(start_point.x - end_point.x, start_point.y - end_point.y);
}

void PathPlanner::get_current_point(point_2d& point)
{
  point.x = current_point_.x;
  point.y = current_point_.y;
  point.angle = current_point_.angle;
}

void PathPlanner::get_final_point(point_2d& point)
{
  point.x = final_point_.x;
  point.y = final_point_.y;
  point.angle = final_point_.angle;
}

int PathPlanner::get_path_update_duration()
{
  return MINI_UPDATE_INTERVAL;
}

// aviod ondemand update too frequently
bool PathPlanner::is_demand_to_update()
{
  return update_type_ == UPDATE_TYPE_DEMAND &&
         ((rclcpp::Clock().now().seconds() - last_demand_update_time_) > MINI_UPDATE_INTERVAL);
}

bool PathPlanner::arrive_path_end_point(point_2d& current_point,
                                        std::vector<point_2d>& executing_path)
{
  point_2d end_point = executing_path.at(executing_path.size() - 1);
  double dist = point_distance(current_point, end_point);
  RCLCPP_INFO(logger_, "The distance from current point(%.2f,%.2f,%.2f) to the end point(%.2f,%.2f,%.2f) is %f",
             current_point.x, current_point.y, current_point.angle,
             end_point.x, end_point.y, end_point.angle, dist);
  bool result = dist < POSITION_TOLERANCE;
  if (result) {
    RCLCPP_INFO(logger_, "path include narrow navigation stage finished!");
    return true;
  }
  return false;
}

void PathPlanner::set_timer(long duration)
{
  RCLCPP_INFO(logger_, "set timer invoke duration: %ld", duration);
  timer_duration_ = duration;
  thread_running_ = true;
  auto fun = [this]() -> void {
    while (thread_running_) {
      std::unique_lock<std::mutex> lck(timer_mtx_);
      if (timer_cv_.wait_for(lck, std::chrono::seconds(timer_duration_)) == std::cv_status::timeout) {
        timer_update();
      }
    }
    RCLCPP_INFO(logger_, "timer thread exit");
  };
  //TODO: crash,why?
  //thread_timer_ = std::make_shared<std::thread>(fun);
}

void PathPlanner::destroy_timer()
{
  RCLCPP_INFO(logger_, "destroy timer!");
  if (thread_timer_ && thread_timer_->joinable()) {
    timer_cv_.notify_one();
    thread_timer_->join();
    thread_timer_ = nullptr;
  }
}

void PathPlanner::convert_constmap_to_binary_map(nav_msgs::msg::OccupancyGrid& global_map,
                                                 std::shared_ptr<BinaryCostMap> costmap)
{
  costmap->resolution = global_map.info.resolution;
  costmap->width = global_map.info.width;
  costmap->height = global_map.info.height;

  uint32_t size_x = costmap->width;
  uint32_t size_y = costmap->height;

  costmap->data.resize(size_x * size_y);

  auto map_cell_values = global_map.data;
  RCLCPP_INFO(logger_, "costmap size: %d", costmap->data.size());

  uint32_t index = 0;
  for (uint32_t i = 0; i < size_y; ++i) {
    for (uint32_t j = 0; j < size_x; ++j) {
      unsigned char value = map_cell_values[index];
      costmap->data[index] = binarization(value);
      ++index;
    }
  }
}

uint8_t PathPlanner::binarization(const int8_t value)
{
  if (value >= threshold_) {
    return (uint8_t)CostMap::OBSTACLE;
  } else {
    return (uint8_t)CostMap::FREE;
  }
}

void PathPlanner::set_executing_path_is_p2p()
{
  executing_path_is_p2p_ = true;
}

void PathPlanner::set_executing_path_is_narrow()
{
  executing_path_is_p2p_ = false;
}

void PathPlanner::execute_segement_navigation(
  std::vector<point_2d> path, bool& p2p_navigating, bool& narrow_navigating)
{
  uint8_t narrow_id = manual_marker_->is_point_in_narrow_area(path.at(0));
  uint32_t len = path.size();
  if ((narrow_id == 0) || (len > 2)) {
    executing_path_is_p2p_ = true;
    p2p_navigating = true;
    narrow_navigating = false;
    narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
    local_path_planner_->stop_p2p_path_navigation();
    RCLCPP_INFO(logger_, "Start p2p navigationt of segement");
    local_path_planner_->start_p2p_path_navigation(path);
  } else if (len == 2) {
    //just support two points in narrow area
    executing_path_is_p2p_ = false;
    p2p_navigating = false;
    narrow_navigating = true;
    //TODO: change to TYPE_ODOM after position mode ready
    narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
    RCLCPP_INFO(logger_, "Start narrow navigationt of segement");
    narrow_path_planner_->start_narrow_path_navigation(path.at(0), path.at(1));
  } else {
    RCLCPP_INFO(logger_, "Path is invalid because the size of points is %d", len);
  }
}

void PathPlanner::save_global_map(nav_msgs::msg::OccupancyGrid& global_map)
{
    uint32_t map_x_size = global_map.info.width;
    uint32_t map_y_size = global_map.info.height;
    std::vector<int8_t> costmap = global_map.data;
    float map_resolution = global_map.info.resolution;
    char* file = "/home/penwang/Code/ros/amr_controller/amr_controller/trajectory/costmap.txt";
    if (remove(file) != 0) {
      RCLCPP_INFO(logger_, "Delete file failed");
    } else {
      RCLCPP_INFO(logger_, "Delete file successfully");
    }

    ofstream ofs;
    ofs.open("/home/penwang/Code/ros/amr_controller/amr_controller/trajectory/costmap.txt",
             ios::out);
    if(!ofs.is_open()) {
      RCLCPP_WARN(logger_, "Open file failed");
      return;
    }
    std::string x_str = std::to_string(map_x_size);
    std::string y_str = std::to_string(map_y_size);
    std::string r_str = std::to_string(map_resolution);
    std::string data_str = "";
    uint32_t size = costmap.size();
    std::string s_str = std::to_string(size);
    ofs << x_str << endl;
    ofs << y_str << endl;
    ofs << r_str << endl;
    ofs << s_str << endl;
    for (uint32_t i = 0; i < size; i++) {
      int8_t map_data = costmap[i];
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

//Position mode
//If the value is positive, counterclockwise rotation, unit: radian
void PathPlanner::adjust_angle_before_navigation(
        std::vector<std::vector<point_2d>>& path_list)
{
  if (path_list.size() == 0) {
    RCLCPP_ERROR(logger_, "Adjust angle failed due to no path list");
    return;
  }
  std::vector<point_2d>& path = path_list.at(0);
  if (path.size() < 2) {
    RCLCPP_ERROR(logger_, "Adjust angle failed due to invalid path");
    return;
  }
  point_2d first_point = path.at(0);
  point_2d second_point = path.at(1);

  bool res = manual_marker_->is_point_in_narrow_area(first_point);
  if (res) {
    RCLCPP_INFO(logger_, "First point is narrow area, ignore angle adjustment");
    return;
  }
  RCLCPP_DEBUG(logger_, "change_mode");
  res = change_mode(POSITION_MODE);
  if (!res) {
    return;
  }
  adjust_angle(first_point, second_point);
  change_mode(VELOCITY_MODE);
}

void PathPlanner::adjust_angle(point_2d& first_point, point_2d& second_point)
{
  double target_angle;
  double val;
  double current_angle = current_point_.angle;
  double delta_x = second_point.x - first_point.x;
  double delta_y = second_point.y - first_point.y;

  double delta_xy = hypot(delta_x, delta_y);
  RCLCPP_INFO(logger_,
    "point1(%.2f,%.2f,%.2f), point2(%.2f,%.2f,%.2f), delta_x=%.2f, delta_y=%.2f, delta_xy=%.2f",
      first_point.x, first_point.y, first_point.angle,
      second_point.x, second_point.y, second_point.angle,
      delta_x, delta_y, delta_xy);
  if (delta_xy != 0) {
    val = asin(delta_y / delta_xy);
  } else {
    val = 0;
  }
  if ((delta_x < 0) && (delta_y >= 0)) {
    //Quadrant 2
    target_angle = M_PI - val;
  } else if ((delta_x < 0) && (delta_y < 0)) {
    //Quadrant 3
    target_angle = -M_PI - val;
  } else {
    //Quadrant 1&4
    target_angle = val;
  }

  double delta_angle = target_angle - current_angle;
  uint32_t count = delta_angle / (M_PI * 2);
  val = delta_angle - (M_PI * 2) * count;

  double adjust_angle;
  if ((val - M_PI) > 0) {
    adjust_angle = val - 2 * M_PI;
  } else if ((val + M_PI) < 0) {
    adjust_angle = val + 2 * M_PI;
  } else {
    adjust_angle = val;
  }

  if (delta_angle != 0) {
    if (fabs(adjust_angle) <= M_PI) {
      RCLCPP_INFO(logger_, "Adjust angle from %f to %f(delta=%f)", current_angle, target_angle, adjust_angle);
    } else {
      RCLCPP_ERROR(logger_, "======Adjust angle from %f to %f(delta=%f) is mistake!!!======",
        current_angle, target_angle, adjust_angle);
    }
    narrow_path_planner_->adjust_angle(adjust_angle, target_angle);
  }
}

//Position mode
//If the value is positive, forward moving, unit: meter
void PathPlanner::adjust_odom_after_navigation(point_2d& final_point)
{
  bool res = change_mode(POSITION_MODE);
  if (!res) {
    return;
  }

  point_2d current_point;
  get_lastest_point(current_point);
  adjust_angle(current_point, final_point);

  double distance_x = final_point.x - current_point.x;
  double distance_y = final_point.y - current_point.y;
  double distance = sqrt(distance_x * distance_x + distance_y * distance_y);

  if (distance > MAX_DISTANCE_TO_TARGET) {
    narrow_path_planner_->adjust_linear_odom(distance, final_point);
    RCLCPP_INFO(logger_, "Adjust linear odom(%f) from (%f,%f) to (%f,%f)",
        distance, current_point.x, current_point.y,
        final_point.x, final_point.y);
  }

  get_lastest_point(current_point);
  double target_angle = final_point.angle;
  double current_angle = current_point.angle;
  double delta_angle = target_angle - current_angle;
  if (delta_angle != 0) {
    narrow_path_planner_->adjust_angle(delta_angle, target_angle);
    RCLCPP_INFO(logger_, "Adjust angle of target position from %f to %f(delta=%f)",
        current_angle, target_angle, delta_angle);
  }

  change_mode(VELOCITY_MODE);
}

//Position mode
//change amr mode, 1: position mode, 2: velocity mode
bool PathPlanner::change_mode(uint8_t mode)
{
  bool res = narrow_path_planner_->change_mode(mode);
  RCLCPP_INFO(logger_, "Change to %s mode %s",
      mode_to_string(mode).c_str(), res ? "success" : "failed");
  return res;
}

std::string PathPlanner::mode_to_string(uint8_t mode)
{
  std::string str;
  switch(mode) {
    case POSITION_MODE:
      str = "postion";
      break;
    case VELOCITY_MODE:
      str = "velocity";
      break;
    default:
      str = "invalid";
  }
  return str;
}

void PathPlanner::init_tf()
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(pub_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  tf2::Quaternion q;
  q.setRPY(0.0f, 0.0f, 0.0f); // yaw, pitch, roll

  // The center pose of the robot in the radar coordinate system.
  // if source_pose set header.stamp, the tf transform will error.
  source_pose_.pose.position.x = 0.0;
  source_pose_.pose.position.y = 0.0;
  source_pose_.pose.position.z = 0.0;
  source_pose_.pose.orientation.x = q.x();
  source_pose_.pose.orientation.y = q.y();
  source_pose_.pose.orientation.z = q.z();
  source_pose_.pose.orientation.w = q.w();
  source_pose_.header.frame_id = source_frame_;

  // the center pose of robot in the map corrdinate system.
  target_pose_.pose.position.x = 0.0;
  target_pose_.pose.position.y = 0.0;
  target_pose_.pose.position.z = 0.0;
  target_pose_.pose.orientation.x = q.w();
  target_pose_.pose.orientation.y = q.y();
  target_pose_.pose.orientation.z = q.z();
  target_pose_.pose.orientation.w = q.w();
  target_pose_.header.stamp = pub_->now();
  target_pose_.header.frame_id = target_frame_;
}

void PathPlanner::get_current_pose(Pose& current_pose)
{
  try {
    // get the transforstamped that pose change from radar coordinate to map coordinate.
    geometry_msgs::msg::TransformStamped t =
        tf_buffer_->lookupTransform(target_frame_, source_frame_, tf2::TimePointZero);

    // transform the robot center pose from radar coordinate to map coordinate.
    Pose pose = tf_buffer_->transform(source_pose_, target_frame_, std::chrono::seconds(10));

    if (target_pose_.header.stamp == pose.header.stamp) {
      return;
    }

    target_pose_.pose.position.x = pose.pose.position.x;
    target_pose_.pose.position.y = pose.pose.position.y;
    target_pose_.pose.position.z = pose.pose.position.z;
    target_pose_.pose.orientation.x = pose.pose.orientation.x;
    target_pose_.pose.orientation.y = pose.pose.orientation.y;
    target_pose_.pose.orientation.z = pose.pose.orientation.z;
    target_pose_.pose.orientation.w = pose.pose.orientation.w;
    target_pose_.header.stamp = pose.header.stamp;
    target_pose_.header.frame_id = pose.header.frame_id;

    RCLCPP_DEBUG(logger_, "transform pose(%f, %f, %f, %f, %f, %f, %f)",
                target_pose_.pose.position.x,
                target_pose_.pose.position.y,
                target_pose_.pose.position.z,
                target_pose_.pose.orientation.x,
                target_pose_.pose.orientation.y,
                target_pose_.pose.orientation.z,
                target_pose_.pose.orientation.w);

    current_pose.pose.position.x = pose.pose.position.x;
    current_pose.pose.position.y = pose.pose.position.y;
    current_pose.pose.position.z = pose.pose.position.z;
    current_pose.pose.orientation.x = pose.pose.orientation.x;
    current_pose.pose.orientation.y = pose.pose.orientation.y;
    current_pose.pose.orientation.z = pose.pose.orientation.z;
    current_pose.pose.orientation.w = pose.pose.orientation.w;
    current_pose.header.stamp = pose.header.stamp;
    current_pose.header.frame_id = pose.header.frame_id;

  } catch (const tf2::TransformException& ex) {
     RCLCPP_ERROR(logger_, "Could not transform %s to %s: %s",
         source_frame_.c_str(), target_frame_.c_str(), ex.what());
    return;
  }
}

void PathPlanner::get_lastest_point(point_2d& current_point)
{
  //wait 1s until the pose does not move
  usleep(1000 * 1000);//sleep 1s

  Pose current_pose;
  get_current_pose(current_pose);
  convert_pose_to_2d_point(current_pose, current_point);
  RCLCPP_INFO(logger_, "get_lastest_point(%.2f, %.2f, %.2f)",
      current_point.x, current_point.y, current_point.angle);
}

}  // namespace navigator
