/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/follow_path_planner.hpp"

#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
// TODO: FollowPathPlanner need be rebuilded refer to the new solution

namespace qrb
{
namespace navigation_manager
{

FollowPathPlanner::FollowPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                                     std::shared_ptr<LocalPathPlanner>& local_path_planner,
                                     std::shared_ptr<MannualMarker>& manual_marker,
                                     std::shared_ptr<NavPlanner>& algorithm,
                                     std::shared_ptr<CostMap2DROS>& cost_map_generator,
                                     std::shared_ptr<VirtualPathManager>& manager,
                                     std::shared_ptr<PidController>& robot_ctrl
                                     )
  : PathPlanner((char*)"follow_path",
                narrow_path_planner,
                local_path_planner,
                manual_marker,
                algorithm,
                cost_map_generator)
{
  thread_name_ = (char*)"follow_path";
  manager_ = manager;
  robot_ctrl_ = robot_ctrl;
  is_doing_path_planner = false;
  msg_queue_working_ = true;
  cost_map_generator_ = cost_map_generator;
  narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
  thread_handle_msg_ =
      std::make_shared<std::thread>(std::mem_fn(&FollowPathPlanner::handle_msg), this);
}

FollowPathPlanner::~FollowPathPlanner()
{
  msg_queue_working_ = false;
  queue_.notify();
  if (thread_handle_msg_->joinable()) {
    thread_handle_msg_->join();
  }
  request_stop_navigation();
  notify_current_path_navigation_complete(true);
}

void FollowPathPlanner::register_publish_twist_callback(publish_twist_func_t cb)
{
  RCLCPP_INFO(logger_, "register_publish_twist_callback");
  publish_twist_cb_ = cb;
}

void FollowPathPlanner::register_get_robot_velocity_callback(get_robot_velocity_func_t cb)
{
  RCLCPP_INFO(logger_, "register_get_robot_velocity_callback");
  get_robot_velocity_cb_ = cb;
}

void FollowPathPlanner::register_publish_real_path_callback(publish_real_path_func_t cb)
{
  RCLCPP_INFO(logger_, "register_publish_real_path_callback");
  publish_real_path_cb_ = cb;
}

void FollowPathPlanner::register_navigation_callback(navigation_completed_func_t cb)
{
  RCLCPP_INFO(logger_, "register_navigation_callback");
  navigation_cb_.push_back(cb);
}

bool FollowPathPlanner::compute_follow_path(bool use_start, uint32_t start,
  uint32_t goal, vector<uint32_t>& list, vector<point_2d>& point_list)
{
  RCLCPP_DEBUG(logger_, "Compute follow path");
  uint32_t start_id;
  if (use_start) {
    start_id = start;
  } else {
    start_id = get_current_point_waypoint_id();
    if (start_id == 0) {
      RCLCPP_INFO(logger_, "Current position is not on a waypoint");
      return false;
    }
  }

  if (!is_waypoint(goal)) {
    RCLCPP_INFO(logger_, "Goal is not a waypoint");
    return false;
  }

  vector<uint32_t> passing_ids;
  bool res = compute_path_by_waypoint(start_id, goal, passing_ids, list, point_list);
  publish_follow_path(point_list);
  return res;
}

bool FollowPathPlanner::compute_follow_path(bool use_start, uint32_t start,
  uint32_t goal, vector<uint32_t>& passing_ids,
  vector<uint32_t>& list, vector<point_2d>& point_list)
{
  RCLCPP_DEBUG(logger_, "Compute follow path with passing waypoints");
  uint32_t start_id;
  if (use_start) {
    start_id = start;
  } else {
    start_id = get_current_point_waypoint_id();
    if (start_id == 0) {
      RCLCPP_INFO(logger_, "Current position is not a waypoint");
      return false;
    }
  }

  if (!is_waypoint(goal)) {
    RCLCPP_INFO(logger_, "Goal is not a waypoint");
    return false;
  }

  bool res = compute_path_by_waypoint(start_id, goal, passing_ids, list, point_list);
  publish_follow_path(point_list);
  return res;
}

bool FollowPathPlanner::request_stop_navigation()
{
  RCLCPP_INFO(logger_, "Request stop navigation");
  is_doing_path_planner = false;
  stop_navigation();
  stop_publish_real_path();
  destroy_path_planner_thread();
  destroy_timer();
  return true;
}

void FollowPathPlanner::request_pause_follow_path()
{
  std::unique_lock<std::mutex> lk(msg_mutex_);
  RCLCPP_INFO(logger_, "Request pause follow path");
  pause_ = true;
  is_doing_path_planner = false;
  pause_move();
}

void FollowPathPlanner::request_resume_follow_path()
{
  std::unique_lock<std::mutex> lk(msg_mutex_);
  RCLCPP_INFO(logger_, "Request resume follow path");
  pause_ = false;
  is_doing_path_planner = true;
}

//dwa
uint64_t FollowPathPlanner::request_follow_path2(Path& path)
{
  if (is_doing_path_planner) {
    RCLCPP_INFO(logger_, "There is a path is in executed state.");
    return 0;
  }

  uint32_t point_size;
  point_list_.clear();
  sub_path_list_.clear();
  pause_ = false;
  uint8_t type = get_point_array(path, point_list_, point_size);
  //check the amr position whether is the scope of start point
  if (point_list_.size() == 0) {
    RCLCPP_WARN(logger_, "There is no path.");
    return 0;
  }
  RCLCPP_INFO(logger_, "178");
  point_2d start_point = point_list_.at(0);
  point_2d current_point;
  get_current_point(current_point);
  double distance = point_distance(current_point, start_point);
  RCLCPP_INFO(logger_, "Current position is %.3f", distance);
  if (distance > 0.5) {
    RCLCPP_WARN(logger_, "Current position(%.3f,%.3f,%.3f) is %f meter away from the start point(%.3f,%.3f,%.3f)",
        current_point.x, current_point.y, current_point.angle, distance,
        start_point.x, start_point.y, start_point.angle);
    return 0;
  }

  // update current navigation id
  current_navigation_msg_id_ = create_message_id();

  publish_follow_path(point_list_);
  RCLCPP_INFO(logger_, "195");
  final_point_ = point_list_.at(point_size - 1);
  RCLCPP_INFO(logger_, "197");
  is_doing_path_planner = true;
  current_path_ = path;

  if (type == TYPE_EVEN_POINT_PATH) {
    follow_path_type_ = TYPE_EVEN_POINT_PATH;
    execute_path_list_.clear();
    RCLCPP_INFO(logger_, "201");
    path_classification(point_list_, execute_path_list_);
    RCLCPP_INFO(logger_, "path classification finished!");
    RCLCPP_INFO(logger_, "path list size: %d", execute_path_list_.size());
    if (execute_path_list_.size() == 1) {
      start_path_navigation_without_narrow_area(execute_path_list_);
    } else {
      start_path_navigation_include_narrow_area(execute_path_list_);
    }
  } else {
    RCLCPP_ERROR(logger_, "Navigation type is error");
    return 0;
  }
  return current_navigation_msg_id_;
}

//pid
uint64_t FollowPathPlanner::request_follow_path(Path& path)
{
  if (is_doing_path_planner) {
    RCLCPP_INFO(logger_, "There is a path is in executed state.");
    return 0;
  }

  uint32_t point_size;
  point_list_.clear();
  path_list_.clear();
  sub_path_list_.clear();
  uint8_t type = get_path_by_path(path, point_list_, point_size);
  generate_path_list(point_list_, path_list_);

  //check the amr position whether is the scope of start point
  if (point_list_.size() == 0) {
    RCLCPP_WARN(logger_, "There is no path.");
    return 0;
  }
  point_2d start_point = point_list_.at(0);
  point_2d current_point;
  get_current_point(current_point);
  double distance = point_distance(current_point, start_point);
  RCLCPP_INFO(logger_, "Current position is %.3f", distance);
  if (distance > 0.5) {
    RCLCPP_WARN(logger_, "Current position(%.3f,%.3f,%.3f) is %f meter away from the start point(%.3f,%.3f,%.3f)",
        current_point.x, current_point.y, current_point.angle, distance,
        start_point.x, start_point.y, start_point.angle);
    return 0;
  }

  // update current navigation id
  current_navigation_msg_id_ = create_message_id();

  publish_follow_path(point_list_);
  final_point_ = point_list_.at(point_size - 1);
  is_doing_path_planner = true;

  if (type == TYPE_WAYPOINT_PATH) {
    follow_path_type_ = TYPE_WAYPOINT_PATH;
    start_path_navigation_without_p2p();
  } else {
    RCLCPP_ERROR(logger_, "Navigation type is error");
    return 0;
  }
  return current_navigation_msg_id_;
}

uint64_t FollowPathPlanner::request_follow_path(uint32_t goal, vector<uint32_t>& passing_ids)
{
  if (is_doing_path_planner) {
    RCLCPP_INFO(logger_, "There is a path is in executed state.");
    return 0;
  }

  uint32_t point_size;
  point_list_.clear();
  path_list_.clear();
  sub_path_list_.clear();
  uint8_t type = get_path_by_waypoint(goal, passing_ids, point_list_, point_size);
  generate_path_list(point_list_, path_list_);

  //check the amr position whether is the scope of start point
  if (point_list_.size() == 0) {
    RCLCPP_WARN(logger_, "There is no path.");
    return 0;
  }
  point_2d start_point = point_list_.at(0);
  point_2d current_point;
  get_current_point(current_point);
  double distance = point_distance(current_point, start_point);
  RCLCPP_INFO(logger_, "Current position is %.3f", distance);
  if (distance > 0.5) {
    RCLCPP_WARN(logger_, "Current position(%.3f,%.3f,%.3f) is %f meter away from the start point(%.3f,%.3f,%.3f)",
        current_point.x, current_point.y, current_point.angle, distance,
        start_point.x, start_point.y, start_point.angle);
    return 0;
  }

  // update current navigation id
  current_navigation_msg_id_ = create_message_id();

  publish_follow_path(point_list_);
  final_point_ = point_list_.at(point_size - 1);
  is_doing_path_planner = true;
  goal_id_ = goal;
  passing_ids_ = passing_ids;
  if (type == TYPE_WAYPOINT_PATH) {
    follow_path_type_ = TYPE_WAYPOINT_PATH;
    start_path_navigation_without_p2p();
  } else {
    RCLCPP_ERROR(logger_, "Navigation type is error");
    return 0;
  }
  return current_navigation_msg_id_;
}

uint32_t FollowPathPlanner::get_passing_waypoint_id(point_2d& current_point)
{
  waypoint_2d wp;
  find_cloest_point(current_point, wp);
  uint32_t id = wp.waypoint_id;
  return id;
}

void FollowPathPlanner::notify_current_path_navigation_complete(bool is_arrive_target)
{
  for (auto it : navigation_cb_) {
    it(current_navigation_msg_id_, is_arrive_target);
  }
}

void FollowPathPlanner::start_path_navigation_without_p2p()
{
  navigation_by_follow_path();
}

void FollowPathPlanner::handle_amr_exception(bool exception)
{
  if (!exception) {
    return;
  }
  request_stop_navigation();
  notify_current_path_navigation_complete(false);
}

bool FollowPathPlanner::arrive_final_target_point_scope(point_2d& current_point,
                                                        point_2d& final_point)
{
  if (!is_doing_path_planner) {
    return false;
  }

  publish_real_path(current_point);

  int index;
  uint32_t path_size = execute_path_list_.size();
  if (path_size == 0) {
    return false;
  }
  double distance = point_distance(current_point, final_point);
  if (distance < 2) {
    RCLCPP_INFO(logger_, "Current position is still %f meter away from the target", distance);
  }
  bool result = distance < POSITION_TOLERANCE;
  if (result) {
    RCLCPP_INFO(logger_, "path list size is %d when arriving fianl target", path_size);
    if (path_size == 1) {
      RCLCPP_INFO(logger_, "Finish follow path navigation!");
      request_stop_navigation();
      notify_current_path_navigation_complete(true);
      return true;
    }
  }
  if (path_size > 1) {
    vector<point_2d> current_execute;
    get_current_executing_path(current_execute);
    RCLCPP_INFO(logger_,
              "current execute path end point x: %f, y: %f",
              current_execute.at(current_execute.size() - 1).x,
              current_execute.at(current_execute.size() - 1).y);
    bool result_end_point = arrive_path_end_point(current_point, current_execute);
    if (result_end_point) {
      RCLCPP_INFO(logger_, "segement path execute finished!");
      return false;
    }
  }

  vector<point_2d> executing_path;
  if (path_execute_index_ >= 0) {
    RCLCPP_INFO(logger_, "path_execute_index_=%d",path_execute_index_);
    executing_path = execute_path_list_.at(path_execute_index_);
  } else {
    executing_path = execute_path_list_.at(0);
  }
  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_DEMAND) &&
      is_out_of_path_range(current_point, executing_path, index)) {
    if (!is_demand_to_update()) {
      return false;
    }
    ondemand_update(executing_path, index);
  }
  return false;
}

void FollowPathPlanner::ondemand_update(vector<point_2d> executing_path, int index)
{
  RCLCPP_INFO(logger_, "ondemand update invoke!");
  acquire_ondemand_lock();
  local_path_planner_->pause_move();
  point_2d correction_path_end_point;
  auto size = executing_path.size();
  correction_path_end_point = executing_path.at(index);
  vector<point_2d> correction_point_list =
      get_navigation_global_path(current_point_, correction_path_end_point);
  for (std::size_t i = index + 1; i < size; i++) {
    correction_point_list.push_back(executing_path.at(i));
  }
  local_path_planner_->start_p2p_path_navigation(correction_point_list);
  last_demand_update_time_ = rclcpp::Clock().now().seconds();
  release_ondemand_lock();
}

void FollowPathPlanner::timer_update()
{
  RCLCPP_INFO(logger_, "timer update invoke!");
  if (!is_doing_path_planner) {
    return;
  }
  int index;
  point_2d current_point;
  vector<point_2d> current_execute;
  get_current_point(current_point);
  get_current_executing_path(current_execute);
  bool arrive_end_point = arrive_path_end_point(current_point, current_execute);
  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_TIMER) && !arrive_end_point &&
      is_out_of_path_range(current_point, current_execute, index)) {
    acquire_ondemand_lock();
    point_2d correction_path_end_point;
    if (path_execute_index_ >= 0) {
      correction_path_end_point = current_execute.at(index);
    } else {  // follow path without narrow path case
      get_final_point(correction_path_end_point);
    }
    vector<point_2d> correction_path =
        get_navigation_global_path(current_point, correction_path_end_point);
    auto size = current_execute.size();
    for (std::size_t i = index + 1; i < size; i++) {
      correction_path.push_back(current_execute.at(i));
    }
    local_path_planner_->start_p2p_path_navigation(correction_path);
    release_ondemand_lock();
  }
}

bool FollowPathPlanner::start_path_navigation_without_narrow_area(
    vector<vector<point_2d>>& path_list)
{
  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    set_timer(duration);
  }
  path_execute_index_ = -1;
  executing_path_is_p2p_ = true;
  narrow_path_planner_->set_current_type(NarrowPathPlanner::TYPE_TF);
  local_path_planner_->start_p2p_path_navigation(path_list.at(0));
  return true;
}

uint8_t FollowPathPlanner::get_point_array(Path path, vector<point_2d>& points, uint32_t& point_size)
{
  point_size = 0;
  point_2d point;
  for (auto pose : path.poses) {
    convert_pose_to_2d_point(pose, point);
    points.push_back(point);
    point_size++;
  }

  // Get the follow path from the waypoints if user only provides the end point
  if (point_size == 1) {
    point_2d current_point;
    get_current_point(current_point);
    point_2d end = points[0];
    manager_->find_follow_path(current_point, end, sub_path_list_);

    points.clear();
    RCLCPP_INFO(logger_, "sub_path_list size=%ld", sub_path_list_.size());
    for (auto sub_info : sub_path_list_) {
      vector<point_2d> sub_points = sub_info.path;
      points.insert(points.end(), sub_points.begin(), sub_points.end());
    }
    point_size = points.size();
    RCLCPP_INFO(logger_, "Get follow path(size=%d) from the waypoints", point_size);
    return TYPE_WAYPOINT_PATH;
  } else {
    // Get the follow path from the user, nothing to do
    RCLCPP_INFO(logger_, "Get follow path(size=%d)", point_size);
    return TYPE_EVEN_POINT_PATH;
  }
}

bool FollowPathPlanner::compute_path_by_waypoint(uint32_t start_id, uint32_t goal_id, 
  vector<uint32_t>& passing_ids, vector<uint32_t>& list, vector<point_2d>& point_list)
{
  uint32_t len = passing_ids.size();
  RCLCPP_INFO(logger_, "get path by waypoint(start_id=%d,goal_id=%d,passing_ids_size=%d)", start_id, goal_id, len);
  point_2d start;
  bool result = manager_->get_waypoint(start_id, start);
  if (!result) {
    RCLCPP_INFO(logger_, "Get follow path failed from the waypoints because start is not waypoint");
    return false;
  }
  point_2d goal;
  result = manager_->get_waypoint(goal_id, goal);
  if (!result) {
    RCLCPP_INFO(logger_, "Get follow path failed from the waypoints because goal is not waypoint");
    return false;
  }

  if (len == 0) {
    compute_path_start_2_goal(start, goal, point_list, list);
  } else {
    vector<point_2d> goals;
    vector<uint32_t> goals_id;
    goals.push_back(start);
    goals_id.push_back(start_id);
    for(uint32_t i = 0; i < len; i++) {
      uint32_t id = passing_ids[i];
      point_2d p;
      if (manager_->get_waypoint(id, p)) {
        goals.push_back(p);
        goals_id.push_back(id);
      }
    }
    goals.push_back(goal);
    goals_id.push_back(goal_id);

    uint32_t goal_len = goals.size();
    bool first_sub = true;
    for(uint32_t i = 0; i < goal_len - 1; i++) {
      point_2d sub_start = goals[i];
      point_2d sub_goal = goals[i + 1];
      vector<point_2d> tmp_path;
      vector<uint32_t> tmp_list;
      RCLCPP_INFO(logger_, "get path from start to goal:%d------->%d", goals_id[i], goals_id[i+1]);
      compute_path_start_2_goal(sub_start, sub_goal, tmp_path, tmp_list);

      uint32_t index = 1;
      for(auto p : tmp_path) {
        if (!first_sub && (index == 1)) {
          index++;
          continue;
        }
        point_list.push_back(p);
      }

      index = 1;
      for(auto id : tmp_list) {
        if (!first_sub && (index == 1)) {
          index++;
          continue;
        }
        list.push_back(id);
      }
      first_sub = false;
    }
  }

  uint32_t point_size = point_list.size();
  RCLCPP_INFO(logger_, "Get follow path(size=%d) from the waypoints", point_size);
  if (point_size == 0) {
    return false;
  }
  return true;
}

uint8_t FollowPathPlanner::get_path_by_path(
  Path& input_path, vector<point_2d>& path, uint32_t& point_size)
{
  point_size = 0;
  point_2d point;
  for (auto pose : input_path.poses) {
    convert_pose_to_2d_point(pose, point);
    path.push_back(point);
    point_size++;
  }

  sub_path_info info;
  info.index = 0;
  info.path = path;
  sub_path_list_.push_back(info);

  RCLCPP_INFO(logger_, "Get follow path(size=%d) from the waypoints", point_size);
  return TYPE_WAYPOINT_PATH;
}

uint8_t FollowPathPlanner::get_path_by_waypoint(
  uint32_t goal_id, vector<uint32_t>& passing_ids, vector<point_2d>& path, uint32_t& point_size)
{
  uint32_t len = passing_ids.size();
  RCLCPP_INFO(logger_, "get path by waypoint(goal_id=%d,passing_ids=%d)", goal_id, len);
  point_2d start;
  get_current_point(start);
  point_2d goal;
  bool result = manager_->get_waypoint(goal_id, goal);
  if (!result) {
    return TYPE_INVALID_PATH;
  }

  if (len == 0) {
    get_path_start_2_goal(start, goal, path, sub_path_list_);
  } else {
    vector<point_2d> goals;
    goals.push_back(start);
    vector<uint32_t> goals_id;
    goals_id.push_back(0);//start waypoint id is 0, just to print log
    for(uint32_t i = 0; i < len; i++) {
      uint32_t id = passing_ids[i];
      point_2d p;
      if (manager_->get_waypoint(id, p)) {
        goals.push_back(p);
        goals_id.push_back(id);
      }
    }
    goals.push_back(goal);
    goals_id.push_back(goal_id);

    uint32_t goal_len = goals.size();
    for(uint32_t i = 0; i < goal_len - 1; i++) {
      point_2d sub_start = goals[i];
      point_2d sub_goal = goals[i + 1];

      RCLCPP_INFO(logger_, "get path from start to goal:%d------->%d", goals_id[i], goals_id[i+1]);
      vector<point_2d> tmp_path;
      vector<sub_path_info> tmp_sub_path;
      get_path_start_2_goal(sub_start, sub_goal, tmp_path, tmp_sub_path);

      for(auto p : tmp_path) {
        path.push_back(p);
      }

      for(auto sub_path : tmp_sub_path) {
        sub_path_list_.push_back(sub_path);
      }
    }
  }

  point_size = path.size();
  RCLCPP_INFO(logger_, "Get follow path(size=%d) from the waypoints", point_size);
  return TYPE_WAYPOINT_PATH;
}

void FollowPathPlanner::get_path_start_2_goal(
  point_2d& start, point_2d& goal, vector<point_2d>& path, vector<sub_path_info>& sub_path)
{
  manager_->find_follow_path(start, goal, sub_path);

  path.clear();
  RCLCPP_INFO(logger_, "sub_path_list size=%ld", sub_path.size());
  for(auto sub_info : sub_path) {
    vector<point_2d> sub_points = sub_info.path;
    path.insert(path.end(), sub_points.begin(), sub_points.end());
  }
  RCLCPP_INFO(logger_, "Get sub path(size=%d) from the waypoints", path.size());
}

void FollowPathPlanner::compute_path_start_2_goal(
  point_2d& start, point_2d& goal, vector<point_2d>& path, vector<uint32_t>& list)
{
  vector<sub_path_info> sub_path;
  manager_->compute_follow_path(start, goal, sub_path, list);

  path.clear();
  RCLCPP_INFO(logger_, "sub_path_list size=%ld", sub_path.size());
  for(auto sub_info : sub_path) {
    vector<point_2d> sub_points = sub_info.path;
    path.insert(path.end(), sub_points.begin(), sub_points.end());
  }
  RCLCPP_INFO(logger_, "Get sub path(size=%d) from the waypoints", path.size());
}

void FollowPathPlanner::start_path_navigation_include_narrow_area(
     vector<vector<point_2d>>& path_list)
{
  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    set_timer(duration);
  }
  create_path_planner_thread(path_list);
}

void FollowPathPlanner::create_path_planner_thread(
    const vector<vector<point_2d>>& path_list)
{
  path_execute_index_ = -1;
  thread_running_ = true;
  auto fun = [this]() -> void {
    for (auto point_list : execute_path_list_) {
      if (!thread_running_) {
        RCLCPP_INFO(logger_, "path thread exit");
        break;
      }
      RCLCPP_INFO(logger_, "execute path planner index: %d", path_execute_index_);
      path_execute_index_++;
      execute_segement_navigation(point_list, executing_path_is_p2p_, executing_path_is_narrow_);
      wait_for_current_path_navigation_finished();
    }
  };
  thread_path_navigation_ = std::make_shared<std::thread>(fun);
  pthread_setname_np(thread_path_navigation_->native_handle(), thread_name_);
}

void FollowPathPlanner::get_current_executing_path(vector<point_2d>& path)
{
  if (path_execute_index_ < 0) {
    path = execute_path_list_.at(0);
  } else {
    path = execute_path_list_.at(path_execute_index_);
  }
}

void FollowPathPlanner::finish_narrow_navigation()
{
  // stop current segement navigation
  stop_navigation();
  notify_current_path_navigation_completed();
}

void FollowPathPlanner::navigation_by_follow_path()
{
  uint32_t len = sub_path_list_.size();
  for(uint32_t i = 0; i < len; i++) {
    send_msg(i, len);
  }
}

void FollowPathPlanner::navigation_by_sub_path()
{
  while(true) {
    point_2d current_point;
    get_current_point(current_point);
    Eigen::Vector3f robot_velocity;
    get_robot_velocity(robot_velocity);

    RCLCPP_DEBUG(logger_, "vel(%.2f,%.2f,%.2f), position(%.2f,%.2f,%.2f)",
                robot_velocity[0], robot_velocity[1], robot_velocity[2],
                current_point.x, current_point.y, current_point.angle);

    Eigen::Vector3d p;
    Eigen::Vector2d vel;
    p.x() = current_point.x;
    p.y() = current_point.y;
    p.z() = current_point.angle;
    vel.x() = robot_velocity[0];
    vel.y() = robot_velocity[2];

    robot_ctrl_->update_state(p, vel);

    double v_x = 0;
    double v_z = 0;
    robot_ctrl_->run(v_x, v_z);
    if (robot_ctrl_->is_path_finished()) {
      robot_ctrl_->reset_controller_flag();
      // execute next sub path
      RCLCPP_INFO(logger_, "-------END SUB PATH NAVIGATION--------");
      publish_twist(0, 0, 0);
      return;
    }
    if ((v_x == 0) && (v_z < 0.18) && (v_z > 0)) {
      v_z = 0.18;
    }

    if ((v_x == 0) && (v_z > -0.18) && (v_z < 0)) {
      v_z = -0.18;
    }

    publish_twist(v_x, 0, v_z);
    usleep(50 * 1000);  // 50ms
  }
}

void FollowPathPlanner::get_robot_velocity(Eigen::Vector3f& robot_vel)
{
  nav_2d_msgs::msg::Twist2D twist;
  get_robot_velocity_cb_(twist);
  robot_vel[0] = twist.x;
  robot_vel[1] = twist.y;
  robot_vel[2] = twist.theta;
}

void FollowPathPlanner::handle_msg()
{
  NavigationMsg msg;

  while (msg_queue_working_) {
    queue_.wait(msg);
    if (msg.type != (int)NavigationMsg::NAVIGATION_BY_SUB_PATH) {
      RCLCPP_ERROR(logger_, "Msg is invalid");
      continue;
    }
    uint32_t sub_path_id = msg.id;
    uint32_t len = sub_path_list_.size();
    if ((len == 0) || (sub_path_id >= len)) {
      RCLCPP_ERROR(logger_, "Sub path is invalid, len=%d, sub_path_id=%d", len, sub_path_id);
      return;
    }

    vector<Eigen::Vector2d> path;
    sub_path_info sub_info = sub_path_list_[sub_path_id];
    vector<point_2d> sub_path = sub_info.path;
    uint32_t point_len = sub_path.size();
    for(uint32_t i = 0; i < point_len; i++) {
      Eigen::Vector2d p;
      p[0] = sub_path[i].x;
      p[1] = sub_path[i].y;
      path.push_back(p);
    }

    if (confirm_sub_path_invalid(sub_path)) {
      RCLCPP_WARN(logger_, "Remove old navigation path and send new path message");
      request_stop_navigation();
      remove_all_msg();
      update_follow_path();
    }

    RCLCPP_INFO(logger_, "======START SUB PATH NAVIGATION(sub_id=%d,len=%d)FROM(%.2f,%.2f,%.2f) TO(%.2f,%.2f,%.2f)======",
          sub_path_id, point_len,
          sub_path[0].x, sub_path[0].y, sub_path[0].angle,
          sub_path[point_len - 1].x, sub_path[point_len - 1].y, sub_path[point_len - 1].angle);

    robot_ctrl_->request_pid_control(path);
    navigation_by_sub_path();
    if (sub_path_id == (len - 1)) {
      request_stop_navigation();
      notify_current_path_navigation_complete(true);
    }
  }
}

void FollowPathPlanner::send_msg(uint32_t id, uint32_t count)
{
  NavigationMsg msg;
  msg.type = (int)NavigationMsg::NAVIGATION_BY_SUB_PATH;
  msg.id = id;
  msg.count = count;
  queue_.push(msg);
}

void FollowPathPlanner::publish_twist(double vx, double vy, double vangle)
{
  std::unique_lock<std::mutex> lk(msg_mutex_);
  if (pause_) {
    return;
  }

  geometry_msgs::msg::Twist twist;
  twist.linear.x = vx;
  twist.linear.y = vy;
  twist.angular.z = vangle;
  RCLCPP_DEBUG(logger_, "Publish velocity_x:%f,velocity_y:%f,velocity_theta:%f",
               twist.linear.x,
               twist.linear.y,
               twist.angular.z);

  if (publish_twist_cb_ != nullptr) {
    publish_twist_cb_(twist);
  } else {
    RCLCPP_ERROR(logger_, "publish_twist_cb_ is nullptr");
  }
}

void FollowPathPlanner::pause_move()
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 0;
  twist.linear.y = 0;
  twist.angular.z = 0;

  if (publish_twist_cb_ != nullptr) {
    publish_twist_cb_(twist);
  } else {
    RCLCPP_ERROR(logger_, "publish_twist_cb_ is nullptr");
  }
}

void FollowPathPlanner::stop_publish_real_path()
{
  real_path_.clear();
}

void FollowPathPlanner::publish_real_path(point_2d& point)
{
  RCLCPP_INFO(logger_, "publish_real_path, size=%ld,nav=%d",
      real_path_.size(), is_doing_path_planner);
  if (!is_doing_path_planner) {
    return;
  }

  point_2d p;
  p.x = point.x;
  p.y = point.y;
  real_path_.push_back(p);
  if (publish_twist_cb_ != nullptr) {
    publish_real_path_cb_(real_path_);
  } else {
    RCLCPP_ERROR(logger_, "publish_real_path_cb_ is nullptr");
  }
  RCLCPP_ERROR(logger_, "836");
}

uint64_t FollowPathPlanner::create_message_id()
{
  // create new message id
  std::unique_lock<std::mutex> lk(msg_mutex_);
  if (msg_id_ == UINT64_MAX) {
    msg_id_ = 0;
  }

  int id = ++msg_id_;
  lk.unlock();
  return id;
}

bool FollowPathPlanner::confirm_sub_path_invalid(vector<point_2d>& path)
{
  uint32_t len = path.size();
  if (len < 2) {
    RCLCPP_ERROR(logger_, "Sub path is valid, len=%d", len);
    return false;
  }

  if (!get_bypassing_obstacle()) {
    RCLCPP_INFO(logger_, "Ingore bypassing obstacle");
    return false;
  }

  point_2d start;
  point_2d end;
  start.x = path[0].x;
  start.y = path[0].y;
  start.angle = path[0].angle;
  end.x = path[len - 1].x;
  end.y = path[len - 1].y;
  end.angle = path[len - 1].angle;

  // confirm virtual path is valid with path
  //bool res = confirm_path_invalid(start, end);
  // confirm virtual path is valid with base shape
  bool res = confirm_path_invalid_with_base_shape(path);
  if (!res) {
    RCLCPP_INFO(logger_, "Sub path is valid");
    return false;
  }

  uint32_t start_id = manager_->get_waypoint_id(start);
  if (start_id == 0) {
    RCLCPP_ERROR(logger_, "Start point is error");
    return false;
  }
  uint32_t end_id = manager_->get_waypoint_id(end);
  if (end_id == 0) {
    RCLCPP_ERROR(logger_, "End point is error");
    return false;
  }

  vector<uint32_t> adjacent_ids;
  adjacent_ids.push_back(end_id);
  manager_->remove_virtual_path(start_id, adjacent_ids);

  adjacent_ids.clear();
  adjacent_ids.push_back(start_id);
  manager_->remove_virtual_path(end_id, adjacent_ids);

  RCLCPP_INFO(logger_, "Sub path is invalid and update path");
  return true;
}

void FollowPathPlanner::remove_all_msg()
{
  queue_.remove();
}

void FollowPathPlanner::update_follow_path()
{
  request_follow_path(goal_id_, passing_ids_);
}

bool FollowPathPlanner::confirm_path_invalid(point_2d& start, point_2d& end)
{
  nav_msgs::msg::OccupancyGrid map;
  get_local_costmap(map);
  convert_costmap_to_binary_map(map, binary_costmap_);
  if (binary_costmap_ == nullptr) {
    RCLCPP_ERROR(logger_, "binary map is null");
    return false;
  }

  // step1: get the coordinate of obstacle
  vector<coordinate> obstacle;
  float resolution = binary_costmap_->resolution;
  uint32_t x = binary_costmap_->width;
  uint32_t y = binary_costmap_->height;
  double origin_x = binary_costmap_->origin_x;
  double origin_y = binary_costmap_->origin_y;

  uint32_t index = 0;
  for (uint32_t i = 0; i < y; ++i) {
    for (uint32_t j = 0; j < x; ++j) {
      uint8_t data = binary_costmap_->data[index];
      if (data == (uint8_t)CostMap::OBSTACLE) {
        coordinate c;
        c.x = j;
        c.y = i;
        obstacle.push_back(c);
      }
      ++index;
    }
  }

  // step2: get the points from start to end
  vector<point_2d> path;
  double max_dist = 0.02;
  manager_->compute_path(start, end, path, max_dist);

  // step3: convert the points in map coordinate to the coordinate in local costmap
  vector<coordinate> local_path;
  vector<point_2d> costmap_path;
  vector<point_2d> costmap_local_path;
  // convert path in map coordinate to local coordinate
  convert_world_map_path_to_cost_map_path(path, costmap_path);
  point_2d current_point;
  get_current_point(current_point);
  // remove the points out of local cost map
  get_local_path(current_point, costmap_path, binary_costmap_, costmap_local_path);
  // convert point_2d to coordinate
  uint32_t len = costmap_local_path.size();
  for (uint32_t i = 0; i < len; ++i) {
    coordinate c;
    c.x = costmap_local_path[i].x;
    c.y = costmap_local_path[i].y;
    local_path.push_back(c);
  }

  // step4: confirm the points is in the osbstacle
  uint32_t obstacle_count = 0;
  uint32_t obstacle_len = obstacle.size();
  uint32_t path_len = local_path.size();
  for (uint32_t i = 0; i < path_len; ++i) {
    coordinate p = local_path[i];
    for (uint32_t j = 0; j < obstacle_len; ++j) {
      coordinate o = obstacle[j];
      if (is_same_coordinate(p, o)) {
        obstacle_count++;
      }
    }
  }

  RCLCPP_INFO(logger_, "obstacle_count=%d, obstacle_len=%d, path_len=%d",
    obstacle_count, obstacle_len, path_len);

  if (obstacle_count > 0) {
    RCLCPP_INFO(logger_, "Current path is invalid");
    return false;
  } else {
    RCLCPP_ERROR(logger_, "Current path is valid, but return invalid for demo");
    return false;
  }
}

void FollowPathPlanner::get_local_costmap(nav_msgs::msg::OccupancyGrid& map)
{
  map = cost_map_generator_->getCostmap();
  RCLCPP_DEBUG(logger_, "get_cost_map map size: %ld", map.data.size());
}

void FollowPathPlanner::convert_costmap_to_binary_map(
                              nav_msgs::msg::OccupancyGrid& map,
                              std::shared_ptr<BinaryCostMap> costmap)
{
  RCLCPP_DEBUG(logger_, "start convert_costmap_to_binary_map");
  if (costmap == nullptr) {
    RCLCPP_ERROR(logger_, "costmap is null");
    return;
  }
  costmap->resolution = map.info.resolution;
  costmap->width = map.info.width;
  costmap->height = map.info.height;
  costmap->origin_x = map.info.origin.position.x;
  costmap->origin_y = map.info.origin.position.y;

  uint32_t size_x = costmap->width;
  uint32_t size_y = costmap->height;
  RCLCPP_DEBUG(logger_, "Binary costmap info, size_x:%d, size_y:%d", size_x, size_y);
  if ((size_x == 0) || (size_y == 0)) {
    RCLCPP_ERROR(logger_, "Conevert binary map failed due to size_x:%d, size_y:%d",
                          size_x, size_y);
    return;
  }

  uint32_t map_size = size_x * size_y;
  costmap->data.reserve(map_size);
  costmap->data.resize(map_size);

  uint32_t malloc_size = costmap->data.size();
  RCLCPP_DEBUG(logger_, "malloc_size:%d", malloc_size);

  uint32_t index = 0;
  uint32_t free_count = 0;
  uint32_t obstacle_count = 0;
  for (uint32_t i = 0; i < size_y; ++i) {
    for (uint32_t j = 0; j < size_x; ++j) {
      int8_t value = map.data[index];
      uint8_t data = binarization(value);
      costmap->data[index] = data;
      if (data == (uint8_t)CostMap::OBSTACLE) {
        obstacle_count++;
      } else if (data == (uint8_t)CostMap::FREE) {
        free_count++;
      }
      ++index;
    }
  }
  RCLCPP_DEBUG(logger_, "free_count:%d, obstacle_count:%d,index:%d",
                 free_count, obstacle_count, index);
}

uint8_t FollowPathPlanner::binarization(const int8_t value)
{
  if (value >= 255) {
    return (uint8_t)CostMap::OBSTACLE;
  } else {
    return (uint8_t)CostMap::FREE;
  }
}

bool FollowPathPlanner::is_same_coordinate(coordinate& c1, coordinate& c2)
{
  if ((c1.x == c2.x) && (c1.y == c2.y)) {
    return true;
  }
  return false;
}

void FollowPathPlanner::convert_world_map_path_to_cost_map_path(
        vector<point_2d>& path, vector<point_2d>& local_path)
{
  nav_msgs::msg::OccupancyGrid local_costmap = cost_map_generator_->getCostmap();
  double origin_x = local_costmap.info.origin.position.x;
  double origin_y = local_costmap.info.origin.position.y;

  uint32_t path_size = path.size();
  if (path_size == 0) {
    RCLCPP_ERROR(logger_, "no path");
    return;
  }

  RCLCPP_INFO(logger_, "local cost map origin_x=%lf, origin_y=%lf, path_size=%d",
            origin_x, origin_y, path_size);
  local_path.clear();
  for (uint32_t i = 0; i < path_size; i++) {
    point_2d point;
    point.x = path[i].x;
    point.y = path[i].y;
    point.angle = path[i].angle;
    convert_2d_point_from_world_map_to_cost_map(point, origin_x, origin_y);
    local_path.push_back(point);
  }
}

void FollowPathPlanner::convert_2d_point_from_world_map_to_cost_map(
  point_2d& point, double origin_x, double origin_y)
{
  double x = point.x;
  double y = point.y;

  // transfor point from world map to cost map
  point.x = x - origin_x;
  point.y = y - origin_y;

  RCLCPP_DEBUG(logger_, "Convert to position(%lf, %lf, %lf) on costmap",
               point.x, point.y, point.angle);
}

void FollowPathPlanner::get_local_path(point_2d current_point,
                                       vector<point_2d>& local_cost_map_path,
                                       std::shared_ptr<BinaryCostMap> local_cost_map,
                                       vector<point_2d>& local_path)
{
  if (local_cost_map == nullptr) {
    RCLCPP_ERROR(logger_, "local cost map is NULL");
    return;
  }
  uint32_t cell_count_x = local_cost_map->width;
  uint32_t cell_count_y = local_cost_map->height;
  double resolution = local_cost_map->resolution;
  double window_width = cell_count_x * resolution;
  double window_height = cell_count_y * resolution;
  // window center shoulb be the current point in local cost map, not world map
  // current point is the position in local cost map
  double window_center_x = current_point.x;
  double window_center_y = current_point.y;

  local_window window;
  window.point1_x = window_center_x - window_width / 2;
  window.point1_y = window_center_y - window_height / 2;
  window.point2_x = window_center_x + window_width / 2;
  window.point2_y = window.point1_y;
  window.point3_x = window_center_x + window_width / 2;
  window.point3_y = window_center_y + window_height / 2;
  window.point4_x = window.point1_x;
  window.point4_y = window.point3_y;

  // local_cost_map_path is global path in local cost map
  uint32_t global_path_size = local_cost_map_path.size();
  if (global_path_size == 0) {
    RCLCPP_ERROR(logger_, "no global path");
    return;
  }
  RCLCPP_INFO(logger_, "global_path_size:%d, cell_count_x=%d, cell_count_y=%d, resolution=%lf,"
                       "window_center(%.2f, %.2f), window(%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f)",
                       global_path_size, cell_count_x, cell_count_y,
                       resolution, window_center_x, window_center_y,
                       window.point1_x, window.point1_y,
                       window.point2_x, window.point2_y,
                       window.point3_x, window.point3_y,
                       window.point4_x, window.point4_y);

  double global_path_p1_x = local_cost_map_path[0].x;
  double global_path_p1_y = local_cost_map_path[0].y;
  RCLCPP_DEBUG(logger_, "g_p1_x=%lf, g_p1_x=%lf", global_path_p1_x, global_path_p1_y);
  // reset the local path before updating
  local_path.clear();

  std::string path_out_of_window_str;
  std::string local_path_str;
  for (uint32_t i = 0; i < global_path_size; i++) {
    double point_x = local_cost_map_path[i].x;
    double point_y = local_cost_map_path[i].y;
    double point_angle = local_cost_map_path[i].angle;

    if (out_of_local_window(window, point_x, point_y)) {
      path_out_of_window_str += std::to_string(point_x) + ",";
      path_out_of_window_str += std::to_string(point_y) + ",";
    } else {
      point_2d local_point;
      local_point.x = point_x;
      local_point.y = point_y;
      local_point.angle = point_angle;
      local_path.push_back(local_point);

      local_path_str += std::to_string(point_x) + ",";
      local_path_str += std::to_string(point_y) + ",";
    }
  }
  RCLCPP_DEBUG(logger_, "Local path: %s, size :%ld",
    local_path_str.c_str(), local_path.size());
  RCLCPP_DEBUG(logger_, "Path out of window: %s, size :%ld",
    path_out_of_window_str.c_str(), global_path_size - local_path.size());
}

bool FollowPathPlanner::out_of_local_window(local_window window, double px, double py)
{
  double point1_x = window.point1_x;
  double point1_y = window.point1_y;
  double point3_x = window.point3_x;
  double point3_y = window.point3_y;

  /**
   *      4______3
   *      |      |
   *      |   P  |
   *      |______|
   *      1      2
   */
  if ((px >= point1_x) && (py >= point1_y) && (px <= point3_x) && (py <= point3_y)) {
    return false;
  }
  return true;
}

uint32_t FollowPathPlanner::get_current_point_waypoint_id()
{
  point_2d current_point;
  get_current_point(current_point);

  vector<uint32_t> list;
  bool result = manager_->get_waypoint_id_list(list);
  if (result) {
    return 0;
  }

  for (int i = 0; i < list.size(); i++) {
    uint32_t waypoint_id = list[i];
    point_2d p;
    manager_->get_waypoint(waypoint_id, p);
    double distance = point_distance(current_point, p);
    if (distance < 0.5) {
      RCLCPP_INFO(logger_, "Nearby waypoint is %d", waypoint_id);
      return waypoint_id;
    }
  }
  RCLCPP_ERROR(logger_, "Current point is not close to the waypoint");
  return 0;
}

bool FollowPathPlanner::is_waypoint(uint32_t id)
{
  point_2d p;
  bool res = manager_->get_waypoint(id, p);
  return res;
}

bool FollowPathPlanner::confirm_shape_invalid(vector<point_2d>& path)
{
  nav_msgs::msg::OccupancyGrid map;
  get_local_costmap(map);
  convert_costmap_to_binary_map(map, binary_costmap_);
  if (binary_costmap_ == nullptr) {
     RCLCPP_ERROR(logger_, "binary map is null");
     return false;
  }

  //step1: get the coordinate of obstacle
  vector<coordinate> obstacle;
  float resolution = binary_costmap_->resolution;
  uint32_t x = binary_costmap_->width;
  uint32_t y = binary_costmap_->height;
  double origin_x = binary_costmap_->origin_x;
  double origin_y = binary_costmap_->origin_y;

  uint32_t index = 0;
  for (uint32_t i = 0; i < y; ++i) {
    for (uint32_t j = 0; j < x; ++j) {
      uint8_t data = binary_costmap_->data[index];
      if (data == (uint8_t)CostMap::OBSTACLE) {
        coordinate c;
        c.x = j;
        c.y = i;
        obstacle.push_back(c);
      }
      ++index;
    }
  }

  //step2: the points is the base shape
  // nothing to do

  //step3: convert the points in map coordinate to the coordinate in local costmap
  vector<coordinate> local_path;
  vector<point_2d> costmap_path;
  vector<point_2d> costmap_local_path;
  // convert path in map coordinate to local coordinate
  convert_world_map_path_to_cost_map_path(path, costmap_path);
  point_2d current_point;
  get_current_point(current_point);
  // remove the points out of local cost map
  get_local_path(current_point, costmap_path, binary_costmap_, costmap_local_path);
  // convert point_2d to coordinate
  uint32_t len = costmap_local_path.size();
  for (uint32_t i = 0; i < len; ++i) {
    coordinate c;
    c.x = costmap_local_path[i].x;
    c.y = costmap_local_path[i].y;
    local_path.push_back(c);
  }

  //step4: confirm the points is in the osbstacle
  uint32_t obstacle_count = 0;
  uint32_t obstacle_len = obstacle.size();
  uint32_t path_len = local_path.size();
  for (uint32_t i = 0; i < path_len; ++i) {
    coordinate p = local_path[i];
    for (uint32_t j = 0; j < obstacle_len; ++j) {
      coordinate o = obstacle[j];
      if (is_same_coordinate(p, o)) {
        obstacle_count++;
      }
    }
  }

  RCLCPP_INFO(logger_, "obstacle_count=%d, obstacle_len=%d, path_len=%d",
    obstacle_count, obstacle_len, path_len);

  if (obstacle_count > 0) {
    RCLCPP_INFO(logger_, "Current shpae is invalid");
    return false;
  } else {
    RCLCPP_ERROR(logger_, "Current shpae is valid, but return invalid for demo");
    return false;
  }
}

bool FollowPathPlanner::confirm_path_invalid_with_base_shape(vector<point_2d>& path)
{
  double px, py, pth;

  for (uint32_t i = 0; i < path.size(); ++i) {
    px = path[i].x;
    py = path[i].y;
    pth = path[i].angle;
    //Get the points of scope from the current point
    vector<point_2d> shape;
    get_base_shape(px, py, pth, shape);
    if (confirm_shape_invalid(shape)) {
      return true;
    }
  }
  return false;
}

void FollowPathPlanner::get_base_shape(
  double px, double py, double pth, vector<point_2d>& shape)
{
  if (BASE_SHAPE_CIRCLE) {
    get_circle_shape(px, py, pth, shape);
  } else {
    get_rect_shape(px, py, pth, shape);
  }
}

void FollowPathPlanner::get_circle_shape(
  double px, double py, double pth, vector<point_2d>& shape)
{
  double x,y;
  double sample_angle;
  double interval = M_PI * 2 / BASE_SHAPE_SAMPLE_COUNT;
  for (uint32_t i = 0; i < BASE_SHAPE_SAMPLE_COUNT; i++) {
    sample_angle = interval * i;
    x = px + BASE_SHAPE_CIRCLE_R * sin(sample_angle);
    y = py + BASE_SHAPE_CIRCLE_R * cos(sample_angle);
    point_2d p;
    p.x = x;
    p.y = y;
    shape.push_back(p);
  }
}

void FollowPathPlanner::get_rect_shape(
  double px, double py, double pth, vector<point_2d>& shape)
{
  double x1 = BASE_SHAPE_LENGTH / 2;
  double y1 = BASE_SHAPE_WIDTH / 2;
  double x2 = -BASE_SHAPE_LENGTH / 2;
  double y2 = BASE_SHAPE_WIDTH / 2;
  double x3 = -BASE_SHAPE_LENGTH / 2;
  double y3 = -BASE_SHAPE_WIDTH / 2;
  double x4 = BASE_SHAPE_LENGTH / 2;
  double y4 = -BASE_SHAPE_WIDTH / 2;

  point_2d p1;
  convert_coordinate_from_base_2_map(x1, y1, px, py, pth, p1);
  point_2d p2;
  convert_coordinate_from_base_2_map(x2, y2, px, py, pth, p2);
  sample_base_shape_point(p1, p2, shape);
  point_2d p3;
  convert_coordinate_from_base_2_map(x3, y3, px, py, pth, p3);
  sample_base_shape_point(p2, p3, shape);
  point_2d p4;
  convert_coordinate_from_base_2_map(x4, y4, px, py, pth, p4);
  sample_base_shape_point(p3, p4, shape);
  point_2d p5;
  convert_coordinate_from_base_2_map(x1, y1, px, py, pth, p5);
  sample_base_shape_point(p4, p5, shape);
}

void FollowPathPlanner::convert_coordinate_from_base_2_map(
  double x, double y, double px, double py, double pth, point_2d& p)
{
  p.x  = px + x * cos(pth) - y * sin(pth);
  p.y  = py + x * sin(pth) + y * cos(pth);
}

void FollowPathPlanner::sample_base_shape_point(
  point_2d& start, point_2d& end, vector<point_2d>& shape)
{
  sample_point_count_ = 2;
  //compute the path of two points
  vector<point_2d> tmp;
  tmp.push_back(start);
  tmp.push_back(end);

  if (sample_point_count_ < (BASE_SHAPE_SAMPLE_COUNT / 4)) {
    compute_and_insert_point(tmp);
  }

  //add points to follow path
  uint32_t len = tmp.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p;
    p.x = tmp[i].x;
    p.y = tmp[i].y;
    shape.push_back(p);
  }
}

void FollowPathPlanner::compute_and_insert_point(
  vector<point_2d>& points)
{
  vector<point_2d> tmp;
  tmp.assign(points.begin(), points.end());
  sample_point_count_++;
  uint32_t len = tmp.size();
  for (uint32_t i = 0; i < (len - 1); i++) {
    point_2d start = tmp[i];
    point_2d end = tmp[i + 1];
    point_2d middle_point;
    compute_middle_point(start, end, middle_point);
    uint32_t index = get_insert_index(points, end);
    if (index != 0) {
      insert_point(middle_point, points, index);
    } else {
      RCLCPP_ERROR(logger_, "Index is invalid, ignore.............");
      continue;
    }
  }

  if (sample_point_count_ < (BASE_SHAPE_SAMPLE_COUNT / 4)) {
    RCLCPP_DEBUG(logger_, "sample_point_count_=%d, continue...", sample_point_count_);
    compute_and_insert_point(points);
  } else {
    RCLCPP_DEBUG(logger_, "sample_point_count_=%d, complete sample", sample_point_count_);
  }
}

void FollowPathPlanner::compute_middle_point(
  point_2d& start, point_2d& end, point_2d& point)
{
  point.x = (start.x + end.x) / 2;
  point.y = (start.y + end.y) / 2;
}

//insert point before the index
void FollowPathPlanner::insert_point(
  point_2d& point, vector<point_2d>& points, uint32_t index)
{
  points.insert(points.begin() + index, point);
}

uint32_t FollowPathPlanner::get_insert_index(vector<point_2d>& points, point_2d& point)
{
  uint32_t len = points.size();
  for(uint32_t i = 0; i < len; i++) {
    point_2d p = points[i];
    if (is_same_position(p, point)) {
      return i;
    }
  }
  return 0;
}

bool FollowPathPlanner::is_same_position(point_2d& p1, point_2d& p2)
{
  RCLCPP_DEBUG(logger_, "p1(%f,%f,%f), p2(%f,%f,%f)",
                 p1.x, p1.y, p1.angle, p2.x, p2.y, p2.angle);
  if ((p1.x == p2.x) && (p1.y == p2.y)) {
    return true;
  }
  return false;
}

bool FollowPathPlanner::get_bypassing_obstacle()
{
  return manager_->get_bypassing_obstacle();
}

void FollowPathPlanner::generate_path_list(std::vector<point_2d>& points, std::vector<waypoint_2d>& path)
{
  uint32_t len = points.size();
  uint32_t last_id = 0;
  for(uint32_t i = 0; i < len; i++) {
    point_2d p = points[i];
    waypoint_2d wp;
    uint32_t id = manager_->get_waypoint_id(p);
    if (id == 0) {
      wp.waypoint_id = last_id;
    } else {
      wp.waypoint_id = id;
      last_id = id;
    }
    wp.point.x = p.x;
    wp.point.y = p.y;
    wp.point.angle = p.angle;

    path.push_back(wp);
  }

  print_follow_path(path, true);
}

void FollowPathPlanner::find_cloest_point(point_2d& current_point, waypoint_2d& cloest_point)
{
  bool find = false;
  uint32_t len = path_list_.size();
  double shortest_distance = DBL_MAX;
  for(uint32_t i = 0; i < len; i++) {
    waypoint_2d tmp = path_list_[i];
    point_2d p = tmp.point;
    double distance = point_distance(current_point, p);
    if (distance < shortest_distance) {
      cloest_point = tmp;
      shortest_distance = distance;
      find = true;
    }
  }
  if (!find) {
    cloest_point.waypoint_id = 0;
    cloest_point.point.x = 0;
    cloest_point.point.y = 0;
    cloest_point.point.angle = 0;
  }
}

void FollowPathPlanner::print_follow_path(std::vector<waypoint_2d>& path, bool print)
{
  if (!print) {
    return;
  }

  string str = "";

  uint32_t len = path.size();
  for(uint32_t i = 0; i < len; i++) {
    waypoint_2d wp = path[i];
    point_2d p = wp.point;
    uint32_t id = wp.waypoint_id;
    str.append("(");

    stringstream buf0;
    buf0.setf(std::ios::fixed);
    buf0 << id;
    str.append(buf0.str());
    str.append(",");

    stringstream buf;
    buf.precision(2);
    buf.setf(std::ios::fixed);
    buf << p.x;
    str.append(buf.str());
    str.append(",");

    stringstream buf1;
    buf1.precision(2);
    buf1.setf(std::ios::fixed);
    buf1 << p.y;
    str.append(buf1.str());
    str.append(",");

    stringstream buf2;
    buf2.precision(2);
    buf2.setf(std::ios::fixed);
    buf2 << p.angle;
    str.append(buf2.str());
    str.append(")");
  }
  RCLCPP_INFO(logger_, "follow_path:%s", str.c_str());
}
}  // namespace navigation_manager
}  // namespace qrb
