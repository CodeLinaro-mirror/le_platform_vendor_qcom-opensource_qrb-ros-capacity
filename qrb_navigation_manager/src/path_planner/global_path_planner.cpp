/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/global_path_planner.hpp"

using namespace cv;

namespace qrb
{
namespace navigation_manager
{

GlobalPathPlanner* GlobalPathPlanner::m_GlobalPathPlanner;

GlobalPathPlanner::GlobalPathPlanner(std::shared_ptr<NarrowPathPlanner>& narrow_path_planner,
                                     std::shared_ptr<LocalPathPlanner>& local_path_planner,
                                     std::shared_ptr<MannualMarker>& mannual_marker,
                                     std::shared_ptr<NavPlanner> & algorithm,
                                     std::shared_ptr<CostMap2DROS>& cost_map_generator
                                     )
  : PathPlanner((char*)"global_path",
                narrow_path_planner,
                local_path_planner,
                mannual_marker,
                algorithm,
                cost_map_generator)
{
  RCLCPP_INFO(logger_, "Creating");
  thread_name_ = (char*)"global_path";
  m_GlobalPathPlanner = this;
  is_doing_path_planner = false;
  create_path_planner_msg_thread("STATE_MACHINE_WORKING");
}

GlobalPathPlanner::~GlobalPathPlanner()
{
  RCLCPP_INFO(logger_, "Destroying");
}

bool GlobalPathPlanner::compute_p2p_path(bool use_start, geometry_msgs::msg::PoseStamped& start,
  geometry_msgs::msg::PoseStamped& goal, nav_msgs::msg::Path& path)
{
  RCLCPP_DEBUG(logger_, "Compute p2p path");
  point_2d start_point, end_point;
  if (use_start) {
    convert_pose_to_2d_point(start, start_point);
  } else {
    get_current_point(start_point);
  }
  convert_pose_to_2d_point(goal, end_point);
  RCLCPP_INFO(logger_, "Compute p2p path from start point(%lf,%lf,%lf) to goal(%lf,%lf,%lf)",
    start_point.x, start_point.y, start_point.angle, end_point.x, end_point.y, end_point.angle);

  if (!confirm_goal_valid(end_point)) {
    RCLCPP_ERROR(logger_, "Compute p2p path failed");
    return false;
  }

  // get cost map and send map to algorithm
  map_update_to_algorithm();

  std::vector<point_2d> nav_path = get_navigation_global_path(start_point, end_point);

  // check navigation is valid
  if (!is_valid_navigation_global_path(nav_path)) {
    RCLCPP_ERROR(logger_, "navigation global path is invalid");
    return false;
  }

  print_navigation_global_path(nav_path);
  uint32_t len = nav_path.size();
  for (uint32_t i = 0; i < len; i++) {
    geometry_msgs::msg::PoseStamped pose;
    point_2d p = nav_path[i];
    generate_pose(p.x, p.y, p.angle, pose);
    path.poses.push_back(pose);
  }

  return true;
}

bool GlobalPathPlanner::update_current_pose(Pose& pose)
{
  RCLCPP_DEBUG(logger_, "GlobalPathPlanner::update_current_pose");
  point_2d current_point;
  convert_pose_to_2d_point(pose, current_point);
  update_current_point(current_point);
  RCLCPP_DEBUG(logger_,
    "update current point(%lf,%lf,%lf)", current_point.x, current_point.y, current_point.angle);
  narrow_path_planner_->update_current_point(current_point);
  local_path_planner_->update_current_point(current_point);

  publish_real_path(current_point);

  // arrive final point, send ARRIVE_TAEGET msg
  bool result = arrive_final_target_point_scope(current_point_, final_point_);
  if (result) {
    NavigationMsg msg;
    msg.id = create_message_id();
    msg.type = NavigationMsg::ARRIVE_TAEGET;
    send_message(msg);
    return true;
  }
  return false;
}

void GlobalPathPlanner::finish_narrow_navigation()
{
  // stop current segement navigation
  stop_navigation();
  notify_current_path_navigation_completed();
}

uint64_t GlobalPathPlanner::request_navigation(geometry_msgs::msg::PoseStamped& pose1,
                                               geometry_msgs::msg::PoseStamped& pose2,
                                               uint8_t type)
{
  RCLCPP_INFO(logger_, "request_navigation");

  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::REQUEST_NAVIGATION;
  msg.nav_type = type;
  remove_requst_navigation_message(msg);
  convert_pose_to_2d_point(pose1, msg.start_point);
  size_t len = queue_.size();
  RCLCPP_INFO(logger_, "send REQUEST_NAVIGATION  start point(%lf,%lf,%lf), queue len = %ld, type = %d",
              msg.start_point.x, msg.start_point.y, msg.start_point.angle, len, type);
  convert_pose_to_2d_point(pose2, msg.end_point);

  if (!confirm_goal_valid(msg.end_point)) {
    RCLCPP_ERROR(logger_, "request navigation failed");
    return 0;
  }

  send_message(msg);
  return msg.id;
}

bool GlobalPathPlanner::request_stop_navigation()
{
  RCLCPP_INFO(logger_, "request_stop_navigation");
  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::STOP_NAVIGATION;
  send_message(msg);
  return true;
}

void GlobalPathPlanner::handle_amr_exception(bool exception)
{
  RCLCPP_INFO(logger_, "handle_amr_exception");
  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::AMR_EXCEPTION;
  msg.exception = exception;
  send_message(msg);
}

bool GlobalPathPlanner::start_path_navigation_without_narrow_area(
    std::vector<std::vector<point_2d>>& path_list)
{
  RCLCPP_INFO(logger_, "start_path_navigation_without_narrow_area");
  adjust_angle_before_navigation(path_list);

  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    set_timer(duration);
  }
  executing_path_is_p2p_ = true;
  path_execute_index_ = 0;
  set_executing_path_is_p2p();
  local_path_planner_->stop_p2p_path_navigation();
  usleep(2 * 1000 * 1000);  // sleep 2s
  local_path_planner_->start_p2p_path_navigation(path_list.at(0));
  return true;
}

void GlobalPathPlanner::start_path_navigation_include_narrow_area(
    std::vector<std::vector<point_2d>>& path_list)
{
  RCLCPP_INFO(logger_, "start_path_navigation_include_narrow_area");
  adjust_angle_before_navigation(path_list);

  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    if (thread_timer_) {
      destroy_timer();
    }
    set_timer(duration);
  }
  create_path_planner_thread(path_list);
}

uint32_t GlobalPathPlanner::get_path_update_duration()
{
  return MINI_UPDATE_INTERVAL;
}

uint64_t GlobalPathPlanner::create_message_id()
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

void GlobalPathPlanner::create_path_planner_msg_thread(std::string thread_name)
{
  int8_t rc = pthread_create(&thread_, NULL, handle_message, NULL);

  if (rc) {
    RCLCPP_ERROR(logger_, "Create global path planner thread failed");
    return;
  }
  pthread_setname_np(thread_, thread_name.c_str());
}

void* GlobalPathPlanner::handle_message(void* arg)
{
  m_GlobalPathPlanner->handle_message_inner();
}

void GlobalPathPlanner::send_message(NavigationMsg& msg)
{
  queue_.push(msg);
}

void GlobalPathPlanner::remove_requst_navigation_message(NavigationMsg& msg)
{
  queue_.remove(msg);
}

void GlobalPathPlanner::handle_message_inner()
{
  NavigationMsg msg;
  while (true) {
    queue_.wait(msg);
    update_state(msg);
  }
}

void GlobalPathPlanner::update_state(NavigationMsg msg)
{
  RCLCPP_INFO(logger_,
              "--------------------Handle navigation state due to receviing "
              ":%s-----------------------",
              NavigationMsg::msg_to_string(msg.type).c_str());
  switch (msg.type) {
    case NavigationMsg::REQUEST_NAVIGATION:
      if (current_state_ == NavigationState::IDLE) {
        enter_state(NavigationState::PLANNING);

        nav_type_ = msg.nav_type;

        start_point_.x = current_point_.x;
        start_point_.y = current_point_.y;
        start_point_.angle = current_point_.angle;
        RCLCPP_INFO(logger_, "recevie REQUEST_NAVIGATION  start point(%lf,%lf,%lf)",
              start_point_.x, start_point_.y, start_point_.angle);

        final_point_.x = msg.end_point.x;
        final_point_.y = msg.end_point.y;
        final_point_.angle = msg.end_point.angle;

        // update current navigation id
        current_navigation_msg_id_ = msg.id;
        planning_path();
      } else if (current_state_ == NavigationState::NAVIGATING) {
        enter_state(NavigationState::PLANNING);
        stop_global_path_navigation();
        notify_current_path_navigation_complete(false);
        RCLCPP_INFO(logger_,
                    "============================Stop P2P naviagtion due to a new "
                    "naviagtion==========================");

        nav_type_ = msg.nav_type;

        start_point_.x = current_point_.x;
        start_point_.y = current_point_.y;
        start_point_.angle = current_point_.angle;
        RCLCPP_INFO(logger_, "start point(%lf,%lf,%lf)", start_point_.x, start_point_.y,
                    start_point_.angle);

        final_point_.x = msg.end_point.x;
        final_point_.y = msg.end_point.y;
        final_point_.angle = msg.end_point.angle;

        // update current navigation id
        current_navigation_msg_id_ = msg.id;
        planning_path();
      }
      break;
    case NavigationMsg::STOP_NAVIGATION:
      if (current_state_ == NavigationState::NAVIGATING) {
        enter_state(NavigationState::IDLE);
        stop_global_path_navigation();
        notify_current_path_navigation_complete(false);
        RCLCPP_INFO(logger_, "==============Stop P2P naviagtion due to sub cmd=================");
      } else if (current_state_ == NavigationState::IDLE ||
                 current_state_ == NavigationState::PLANNING) {
        RCLCPP_INFO(logger_, "STOP_NAVIGATION error, current state is IDLE");
      }
      break;
    case NavigationMsg::AMR_EXCEPTION:
      narrow_path_planner_->notify_amr_exception(msg.exception);
      if (current_state_ == NavigationState::NAVIGATING) {
        enter_state(NavigationState::IDLE);
        stop_global_path_navigation();
        notify_current_path_navigation_complete(false);
        RCLCPP_INFO(logger_, "==============Stop P2P naviagtion due to amr exception============");
      } else if (current_state_ == NavigationState::IDLE ||
                 current_state_ == NavigationState::PLANNING) {
        RCLCPP_INFO(logger_, "AMR_EXCEPTION error, current state is IDLE or PLANNING");
      }
      break;
    case NavigationMsg::ARRIVE_TAEGET:
      if (current_state_ == NavigationState::NAVIGATING) {
        if (nav_type_ != (uint8_t)Navigation_Type::AE) {
          adjust_odom_after_navigation(final_point_);
        }
        enter_state(NavigationState::IDLE);
        stop_global_path_navigation();
        notify_current_path_navigation_complete(true);
        RCLCPP_INFO(logger_, "========Stop P2P naviagtion due to arriving target position========");
      }
      break;
    default:
      break;
  }
}

void GlobalPathPlanner::stop_global_path_navigation()
{
  is_doing_path_planner = false;
  stop_publish_real_path();
  stop_navigation();
  destroy_path_planner_thread();
  destroy_timer();
  // TODO: this is bug, whey here is not executed?
  RCLCPP_DEBUG(logger_, "stop_global_path_navigation");
}

void GlobalPathPlanner::enter_state(NavigationState state)
{
  RCLCPP_INFO(logger_, "enter_state old state:%s, new state:%s",
              state_to_string(current_state_).c_str(), state_to_string(state).c_str());
  current_state_ = state;
}

void GlobalPathPlanner::planning_path()
{
  // get cost map and send map to algorithm
  map_update_to_algorithm();

  RCLCPP_INFO(logger_, "get navigation global path from start point(%lf,%lf,%lf) to fianl point(%lf,%lf,%lf)",
              start_point_.x, start_point_.y, start_point_.angle,
              final_point_.x, final_point_.y, final_point_.angle);

  // get narrow ino and send to algorithm
  // get nav path from algorithm, nav path is the path in world map
  std::vector<point_2d> path = get_navigation_global_path(start_point_, final_point_);

  // check navigation is valid
  if (!is_valid_navigation_global_path(path)) {
    RCLCPP_ERROR(logger_, "navigation global path is not valid");
    enter_state(NavigationState::IDLE);
    stop_global_path_navigation();
    notify_current_path_navigation_complete(false);
    RCLCPP_INFO(logger_,
                "============================Stop P2P naviagtion due to invalid global "
                "path==========================");
    return;
  }

  global_path_ = path;
  print_navigation_global_path(path);

  // global path classification
  execute_path_list_.clear();
  path_classification(path, execute_path_list_);

  // start navigation
  uint32_t len = execute_path_list_.size();
  RCLCPP_INFO(logger_, "executing path size is %d", len);
  if (len == 1) {
    enter_state(NavigationState::NAVIGATING);
    is_doing_path_planner = true;
    arrived_goal = false;
    start_path_navigation_without_narrow_area(execute_path_list_);
  } else if (len > 1) {
    enter_state(NavigationState::NAVIGATING);
    is_doing_path_planner = true;
    arrived_goal = false;
    start_path_navigation_include_narrow_area(execute_path_list_);
  } else {
    RCLCPP_ERROR(logger_,
      "navigation global path classification, the path list size(%d) is error", len);
    enter_state(NavigationState::IDLE);
    is_doing_path_planner = false;
    stop_global_path_navigation();
    notify_current_path_navigation_complete(false);
    RCLCPP_INFO(logger_,
                "============================Stop P2P naviagtion due to invalid gloabl "
                "path==========================");
  }
}

bool GlobalPathPlanner::deviation_from_path(point_2d point)
{
  return false;
}

void GlobalPathPlanner::register_navigation_callback(navigation_completed_func_t cb)
{
  RCLCPP_INFO(logger_, "register_navigation_callback");
  navigation_cb_.push_back(cb);
}

void GlobalPathPlanner::register_publish_real_path_callback(publish_real_path_func_t cb)
{
  RCLCPP_INFO(logger_, "register_publish_real_path_callback");
  publish_real_path_cb_ = cb;
}

void GlobalPathPlanner::notify_current_path_navigation_complete(bool is_arrive_target)
{
  for (auto it : navigation_cb_) {
    it(current_navigation_msg_id_, is_arrive_target);
  }
}

bool GlobalPathPlanner::is_valid_navigation_global_path(std::vector<point_2d>& path)
{
  if (path.size() < 2) {
    RCLCPP_WARN(logger_, "Invalid navigation global path size = %ld", path.size());
    return false;
  }
  // TODO:just for test
  if (path.size() > 10000) {
    RCLCPP_WARN(logger_, "Invalid navigation global path size = %ld", path.size());
    return false;
  }
  RCLCPP_INFO(logger_, "Valid navigation global path size = %ld", path.size());
  return true;
}

void GlobalPathPlanner::timer_update()
{
  if (!is_doing_path_planner) {
    return;
  }
  int index;
  point_2d current_point;
  std::vector<point_2d> current_execute;
  get_current_point(current_point);
  get_current_executing_path(current_execute);

  bool arrive_end_point = false;
  if (current_execute.size() != 0) {
    arrive_end_point = arrive_path_end_point(current_point, current_execute);
  }
  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_TIMER) && !arrive_end_point &&
      is_out_of_path_range(current_point, current_execute, index)) {
    acquire_ondemand_lock();
    point_2d correction_path_end_point;

    if (path_execute_index_ >= 0) {
      correction_path_end_point = current_execute.at(current_execute.size() - 1);
    } else {  // global path without narrow path case
      get_final_point(correction_path_end_point);
    }

    RCLCPP_INFO(logger_, "timer_update");

    std::vector<point_2d> correction_path =
        get_navigation_global_path(current_point, correction_path_end_point);

    local_path_planner_->stop_p2p_path_navigation();
    usleep(2 * 1000 * 1000);  // sleep 2s
    local_path_planner_->start_p2p_path_navigation(correction_path);
    release_ondemand_lock();
  }
}

void GlobalPathPlanner::ondemand_update(std::vector<point_2d> executing_path, int index)
{
  acquire_ondemand_lock();
  RCLCPP_INFO(logger_, "ondemand_update, index=%d", index);
  local_path_planner_->pause_move();
  point_2d correction_path_end_point;

  correction_path_end_point = executing_path.at(executing_path.size() - 1);
  std::vector<point_2d> correction_point_list =
      get_navigation_global_path(current_point_, correction_path_end_point);

  local_path_planner_->stop_p2p_path_navigation();
  usleep(2 * 1000 * 1000);  // sleep 2s
  local_path_planner_->start_p2p_path_navigation(correction_point_list);
  last_demand_update_time_ = rclcpp::Clock().now().seconds();
  release_ondemand_lock();
}

bool GlobalPathPlanner::arrive_final_target_point_scope(point_2d& current_point,
                                                        point_2d& final_point)
{
  if (!is_doing_path_planner) {
    return false;
  }

  int index;
  // arrive final target point of navigation
  double distance = point_distance(current_point, final_point);
  RCLCPP_DEBUG(logger_,
      "There is %f meter from current point(%.2f,%.2f,%.2f) to the target point(%.2f,%.2f,%.2f)",
      distance, current_point.x, current_point.y, current_point.angle,
      final_point.x, final_point.y, final_point.angle);
  if (distance < POSITION_TOLERANCE) {
    if (execute_path_list_.size() == 1) {
      RCLCPP_DEBUG(logger_, "path without narrow navigation finished!");
    } else {
      RCLCPP_INFO(logger_, "path include narrow navigation all finished!");
    }

    if (!arrived_goal) {
      arrived_goal = true;
      local_path_planner_->stop_p2p_path_navigation();
      RCLCPP_INFO(logger_, "Arrived final goal and stop navigation");
    }

    return true;
  }

  // confirm current segement navigation is the last segement
  uint32_t path_list_size = execute_path_list_.size();
  if (path_execute_index_ == (path_list_size - 1)) {
    RCLCPP_DEBUG(logger_, "This is the last segement navigation, wait to arrived the final point");
    return false;
  } else if (path_execute_index_ >= path_list_size) {
    RCLCPP_DEBUG(logger_,
                 "Ignore segement navigation end point becasue excute index is error(%d>=%d)",
                 path_execute_index_, path_list_size);
    return false;
  }

  // arrive current segement navigation end point
  std::vector<point_2d> current_execute;
  get_current_executing_path(current_execute);
  if (current_execute.size() == 0) {
    RCLCPP_WARN(logger_, "Ignore segement navigation end point becasue there is no ececuting path");
    stop_navigation();
    notify_current_path_navigation_completed();
    return false;
  }

  // stop current segement navigation if arrive the end point of the current segement path
  bool result_end_point = arrive_path_end_point(current_point, current_execute);
  if (result_end_point) {
    RCLCPP_INFO(logger_, "Finish the current segement navigation as the end point is reached");
    stop_navigation();
    notify_current_path_navigation_completed();
    return false;
  }

  // there is only one point of p2p path left, so it can be thought of as the end point
  if (executing_path_is_p2p_) {
    uint32_t count = local_path_planner_->get_prune_point_of_local_path();
    if (count == 1) {
      RCLCPP_INFO(logger_,
                  "Finish the current segement navigation as only one point of p2p path left");
      stop_navigation();
      notify_current_path_navigation_completed();
      return false;
    }
  }

  // ondemand update and check the current point is out of global path range
  std::vector<point_2d> executing_path;
  if (path_execute_index_ >= 0) {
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

void GlobalPathPlanner::get_current_executing_path(std::vector<point_2d>& path)
{
  uint32_t path_list_size = execute_path_list_.size();
  if (path_list_size == 0) {
    RCLCPP_WARN(logger_, "Get current path failed because path list size is 0");
    return;
  }
  if (path_execute_index_ < 0) {
    RCLCPP_WARN(logger_, "Maybe a error for path_execute_index");
    path = execute_path_list_.at(0);
  } else {
    if (path_execute_index_ >= path_list_size) {
      RCLCPP_WARN(logger_,
                  "Get current path failed because index(%d) must be less than list size(%d)",
                  path_execute_index_, path_list_size);
      return;
    }
    path = execute_path_list_.at(path_execute_index_);
  }
}

void GlobalPathPlanner::create_path_planner_thread(const std::vector<std::vector<point_2d>>& path_list)
{
  path_execute_index_ = -1;
  thread_running_ = true;
  auto fun = [this, &path_list]() -> void {
    for (auto path : path_list) {
      if (!thread_running_) {
        break;
      }
      path_execute_index_++;
      execute_segement_navigation(path, executing_path_is_p2p_, executing_path_is_narrow_);
      wait_for_current_path_navigation_finished();
    }
  };
  thread_path_navigation_ = std::make_shared<std::thread>(fun);
  pthread_setname_np(thread_path_navigation_->native_handle(), thread_name_);
}

std::string GlobalPathPlanner::state_to_string(NavigationState state)
{
  std::string state_str;
  switch (state) {
    case NavigationState::IDLE:
      state_str = "IDLE";
      break;
    case NavigationState::PLANNING:
      state_str = "PLANNING";
      break;
    case NavigationState::NAVIGATING:
      state_str = "NAVIGATING";
      break;
    default:
      state_str = "INVALID";
      break;
  }
  return state_str;
}

void GlobalPathPlanner::print_navigation_global_path(vector<point_2d> path)
{
  string str = "";

  uint32_t len = path.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p = path[i];
    str.append("(");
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
  RCLCPP_INFO(logger_, "navigation_global_path:%s", str.c_str());
}

void GlobalPathPlanner::stop_publish_real_path()
{
  std::unique_lock<std::mutex> lk(mutex_);
  draw_real_path();
  real_path_.clear();
}

void GlobalPathPlanner::publish_real_path(point_2d& point)
{
  std::unique_lock<std::mutex> lk(mutex_);
  RCLCPP_DEBUG(logger_, "publish_real_path, size=%ld,nav=%d",
      real_path_.size(), is_doing_path_planner);
  if (!is_doing_path_planner) {
    return;
  }
  point_2d p;
  p.x = point.x;
  p.y = point.y;
  real_path_.push_back(p);
  if (publish_real_path_cb_ != nullptr) {
    publish_real_path_cb_(real_path_);
  } else {
    RCLCPP_ERROR(logger_, "publish_real_path_cb_ is nullptr");
  }
}

void GlobalPathPlanner::draw_real_path()
{
  magnification_ = 100;  // magnification_ > 0

  src_ = Mat(480 * 5, 640 * 5, CV_8UC3, Scalar(255, 255, 255));
  src_.setTo(255);
  Scalar red = Scalar(0, 0, 255);  // BGR
  draw_global_path(global_path_);

  uint32_t len = real_path_.size();
  if (len == 0) {
    return;
  }
  RCLCPP_INFO(logger_, "Draw real path(%d)", len);
  for (uint32_t i = 0; i < (len - 1); i++) {
    point_2d ps = real_path_[i];
    point_2d pe = real_path_[i + 1];
    double start_x = ps.x;
    double start_y = ps.y;
    double end_x = pe.x;
    double end_y = pe.y;
    magnification(start_x, start_y);
    magnification(end_x, end_y);
    convert_to_image_point(start_x, start_y);
    convert_to_image_point(end_x, end_y);

    Point start(start_x, start_y);
    Point end(end_x, end_y);

    draw_line(start, end, red);
  }
  // Need to remove this line, otherwise build failed with recipe
  imwrite("real_path.png", src_);
}

void GlobalPathPlanner::draw_global_path(std::vector<point_2d>& path)
{
  Scalar green = Scalar(0, 255, 0);  // BGR
  uint32_t size = path.size();
  if (size < 2) {
    return;
  }
  RCLCPP_DEBUG(logger_, "Draw global path(size = %d)", size);
  for (uint32_t i = 0; i < (size - 1); i++) {
    double start_x = path[i].x * magnification_;
    double start_y = path[i].y * magnification_;
    double end_x = path[i + 1].x * magnification_;
    double end_y = path[i + 1].y * magnification_;
    RCLCPP_DEBUG(logger_, "Draw_global_path on cost map(%lf,%lf)", start_x, start_y);
    convert_to_image_point(start_x, start_y);
    convert_to_image_point(end_x, end_y);
    RCLCPP_DEBUG(logger_, "Draw_global_path(%lf,%lf)", start_x, start_y);
    Point start(start_x, start_y);
    Point end(end_x, end_y);

    draw_line(start, end, green);
  }
}

void GlobalPathPlanner::draw_line(Point start, Point end, Scalar color)
{
  // Need to remove this line, otherwise build failed with recipe
  cv::line(src_, start, end, color, 1, 8);
}

/*             width
 *          __________x
 *         |   p      |
 * heigth  |    |-----|
 *       y |____|_____|
 */
void GlobalPathPlanner::convert_to_image_point(double& x, double& y)
{
  double image_width = 5 * magnification_;   // resolution * local_cost_map width
  double image_heigth = 5 * magnification_;  // resolution * local_cost_map heigth
  double tmp_x = x;
  double tmp_y = y;
  x = image_width - tmp_y;
  y = image_heigth - tmp_x;
}

void GlobalPathPlanner::magnification(double& x, double& y)
{
  x = x * magnification_;
  y = y * magnification_;
}

void GlobalPathPlanner::generate_pose(double& x, double& y, double& z,
                                      geometry_msgs::msg::PoseStamped& pose)
{
  // pose.header.stamp = clock.now();
  pose.header.frame_id = "map";

  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = 0;

  tf2::Quaternion quat;
  quat.setRPY(0, 0, z);
  pose.pose.orientation.x = quat.x();
  pose.pose.orientation.y = quat.y();
  pose.pose.orientation.z = quat.z();
  pose.pose.orientation.w = quat.w();
}
}  // namespace navigation_manager
}  // namespace qrb
