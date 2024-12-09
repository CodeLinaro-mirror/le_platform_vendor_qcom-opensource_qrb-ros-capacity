/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "path_planner/global_path_planner.hpp"

using namespace cv;

namespace qrb {
namespace navigation_manager {

GlobalPathPlanner *GlobalPathPlanner::m_GlobalPathPlanner;

GlobalPathPlanner::GlobalPathPlanner(
    std::shared_ptr<NarrowPathPlanner> &narrow_path_planner,
    std::shared_ptr<LocalPathPlanner> &local_path_planner,
    std::shared_ptr<MannualMarker> &mannual_marker,
    std::shared_ptr<NavPlanner> &algorithm,
    std::shared_ptr<CostMap2DROS> &cost_map_generator,
    std::shared_ptr<VirtualPathManager> &manager)
    : PathPlanner((char *)"global_path", narrow_path_planner,
                  local_path_planner, mannual_marker, algorithm,
                  cost_map_generator) {
  RCLCPP_INFO(logger_, "Creating");
  thread_name_ = (char *)"global_path";
  manager_ = manager;
  m_GlobalPathPlanner = this;
  is_doing_path_planner = false;
  disable_global_path_update_ = false;
  emergency_ = false;
  update_global_path_count_ = 0;
  cost_map_generator_ = cost_map_generator;
  last_time_ = 0;
  navigation_timeout_duration_ = 0;
  base_stop_moving_duration_ = 0;
  last_update_time_out_of_path_= 0;
  developer_mode_ = false;
  ignore_adjusting_goal_angle_ = false;
  create_path_planner_msg_thread("STATE_MACHINE_WORKING");
}

GlobalPathPlanner::~GlobalPathPlanner() { RCLCPP_INFO(logger_, "Destroying"); }

void GlobalPathPlanner::set_global_path_update_flag(bool val) {
  disable_global_path_update_ = val;
}

bool GlobalPathPlanner::compute_p2p_path(bool use_start,
                                         geometry_msgs::msg::PoseStamped &start,
                                         geometry_msgs::msg::PoseStamped &goal,
                                         nav_msgs::msg::Path &path) {
  RCLCPP_DEBUG(logger_, "Compute p2p path, start=%d", use_start);
  point_2d start_point, end_point;
  if (use_start) {
    convert_pose_to_2d_point(start, start_point);
  } else {
    get_current_point(start_point);
  }
  convert_pose_to_2d_point(goal, end_point);
  RCLCPP_INFO(
      logger_,
      "Compute p2p path from start point(%.2f,%.2f,%.2f) to goal(%.2f,%.2f,%.2f)",
      start_point.x, start_point.y, start_point.angle, end_point.x, end_point.y,
      end_point.angle);

  if (!confirm_goal_valid(end_point)) {
    RCLCPP_ERROR(logger_, "Compute p2p path failed");
    return false;
  }

  // get cost map and send map to algorithm
  map_update_to_algorithm();

  std::vector<point_2d> nav_path =
      get_navigation_global_path(start_point, end_point);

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

bool GlobalPathPlanner::update_current_pose(Pose &pose) {
  RCLCPP_DEBUG(logger_, "GlobalPathPlanner::update_current_pose");
  point_2d current_point;
  convert_pose_to_2d_point(pose, current_point);
  update_current_point(current_point);
  if (is_doing_path_planner) {
    RCLCPP_INFO(logger_, "update current point(%.2f,%.2f,%.2f)", current_point.x,
                current_point.y, current_point.angle);
  }
  narrow_path_planner_->update_current_point(current_point);
  local_path_planner_->update_current_point(current_point);

  publish_real_path(current_point);

  // arrive final point, send ARRIVE_TAEGET msg
  bool result = arrive_final_target_point_scope(current_point, final_point_);
  if (result) {
    RCLCPP_INFO(logger_, "Send arriving target message");
    NavigationMsg msg;
    msg.id = create_message_id();
    msg.type = NavigationMsg::ARRIVE_TAEGET;
    send_message(msg);
    return true;
  }
  return false;
}

void GlobalPathPlanner::finish_narrow_navigation() {
  // stop current segement navigation
  stop_navigation();
  notify_current_path_navigation_completed();
}

void GlobalPathPlanner::register_get_current_point_callback(get_current_point_func_t cb)
{
  RCLCPP_INFO(logger_, "register_get_current_point_callback");
  get_current_point_cb_ = cb;
}

uint64_t
GlobalPathPlanner::request_navigation(geometry_msgs::msg::PoseStamped &pose1,
                                      geometry_msgs::msg::PoseStamped &pose2,
                                      uint8_t type) {
  RCLCPP_INFO(logger_, "request_navigation");

  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::REQUEST_NAVIGATION;
  msg.nav_type = type;
  remove_requst_navigation_message(msg);
  convert_pose_to_2d_point(pose1, msg.start_point);
  size_t len = queue_.size();
  convert_pose_to_2d_point(pose2, msg.end_point);
  RCLCPP_INFO(logger_,
              "Start P2P navigation from(%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f),"
              "queue len = %ld, type = %d",
              msg.start_point.x, msg.start_point.y, msg.start_point.angle,
              msg.end_point.x, msg.end_point.y, msg.end_point.angle,
              len, type);

  if (!confirm_goal_valid(msg.end_point)) {
    RCLCPP_ERROR(logger_, "request navigation failed");
    return 0;
  } else {
    RCLCPP_INFO(logger_, "goal is valid");
  }

  send_message(msg);
  return msg.id;
}

uint64_t
GlobalPathPlanner::request_qrb_navigation(geometry_msgs::msg::PoseStamped &pose1,
                                      point_2d &goal,
                                      uint8_t type) {
  RCLCPP_INFO(logger_, "request_qrb_navigation");

  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::REQUEST_NAVIGATION;
  msg.nav_type = type;
  remove_requst_navigation_message(msg);
  convert_pose_to_2d_point(pose1, msg.start_point);
  size_t len = queue_.size();
  msg.end_point.x = goal.x;
  msg.end_point.y = goal.y;
  msg.end_point.angle = goal.angle;
  RCLCPP_INFO(logger_,
              "Start qrb P2P navigation from(%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f),"
              "queue len = %ld, type = %d",
              msg.start_point.x, msg.start_point.y, msg.start_point.angle,
              msg.end_point.x, msg.end_point.y, msg.end_point.angle,
              len, type);

  if (!confirm_goal_valid(msg.end_point)) {
    RCLCPP_ERROR(logger_, "request navigation failed");
    return 0;
  } else {
    RCLCPP_INFO(logger_, "goal is valid");
  }

  ignore_adjusting_goal_angle_ = true;
  send_message(msg);
  return msg.id;
}

bool GlobalPathPlanner::request_stop_navigation() {
  RCLCPP_INFO(logger_, "request_stop_navigation");
  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::STOP_NAVIGATION;
  send_message(msg);
  return true;
}

void GlobalPathPlanner::handle_amr_exception(bool exception) {
  RCLCPP_INFO(logger_, "handle_amr_exception");
  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::AMR_EXCEPTION;
  msg.exception = exception;
  send_message(msg);
}

void GlobalPathPlanner::handle_emergency(bool enter) {
  RCLCPP_INFO(logger_, "handle_emergency, emergency=%d", enter);
  emergency_ = enter;
}

void GlobalPathPlanner::set_developer_mode(bool val) {
  developer_mode_ = val;
}

bool GlobalPathPlanner::start_path_navigation_without_narrow_area(
    std::vector<std::vector<point_2d>> &path_list) {
  RCLCPP_INFO(logger_, "start_path_navigation_without_narrow_area");
  adjust_angle_before_navigation(path_list);

  int update_type = get_update_type();
  if (update_type == UPDATE_TYPE_TIMER) {
    long duration = get_path_update_duration();
    set_timer(duration);
  }
  executing_path_is_p2p_ = true;
  set_executing_path_is_p2p();
  local_path_planner_->stop_p2p_path_navigation();
  local_path_planner_->start_p2p_path_navigation(path_list.at(0));
  return true;
}

void GlobalPathPlanner::start_path_navigation_include_narrow_area(
    std::vector<std::vector<point_2d>> &path_list) {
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

uint32_t GlobalPathPlanner::get_path_update_duration() {
  return MINI_UPDATE_INTERVAL;
}

uint64_t GlobalPathPlanner::create_message_id() {
  // create new message id
  std::unique_lock<std::mutex> lk(msg_mutex_);
  if (msg_id_ == UINT64_MAX) {
    msg_id_ = 0;
  }

  int id = ++msg_id_;
  lk.unlock();
  return id;
}

void GlobalPathPlanner::create_path_planner_msg_thread(
    std::string thread_name) {
  int8_t rc = pthread_create(&thread_, NULL, handle_message, NULL);

  if (rc) {
    RCLCPP_ERROR(logger_, "Create global path planner thread failed");
    return;
  }
  pthread_setname_np(thread_, thread_name.c_str());
}

void *GlobalPathPlanner::handle_message(void *arg) {
  m_GlobalPathPlanner->handle_message_inner();
}

void GlobalPathPlanner::send_message(NavigationMsg &msg) { queue_.push(msg); }

void GlobalPathPlanner::remove_requst_navigation_message(NavigationMsg &msg) {
  queue_.remove(msg);
}

void GlobalPathPlanner::handle_message_inner() {
  NavigationMsg msg;
  while (true) {
    queue_.wait(msg);
    update_state(msg);
  }
}

void GlobalPathPlanner::update_state(NavigationMsg msg) {
  if (!is_doing_path_planner && (msg.type == NavigationMsg::UPDATE_NAVIGATION)) {
    RCLCPP_INFO(logger_, "Ignore %s state because current is not navigating",
              NavigationMsg::msg_to_string(msg.type).c_str());
    return;
  }
  RCLCPP_INFO(logger_,
              "==================================Handle navigation state due "
              "to receviing:%s",
              NavigationMsg::msg_to_string(msg.type).c_str());
  switch (msg.type) {
    case NavigationMsg::REQUEST_NAVIGATION:
      if (current_state_ == NavigationState::IDLE) {
        nav_type_ = msg.nav_type;
        start_point_.x = current_point_.x;
        start_point_.y = current_point_.y;
        start_point_.angle = current_point_.angle;
        final_point_.x = msg.end_point.x;
        final_point_.y = msg.end_point.y;
        final_point_.angle = msg.end_point.angle;
        RCLCPP_INFO(logger_, "recevie REQUEST_NAVIGATION, start point(%.2f,%.2f,%.2f), goal(%.2f,%.2f,%.2f)",
              start_point_.x, start_point_.y, start_point_.angle,
              final_point_.x, final_point_.y, final_point_.angle);

        if (is_nearby(start_point_, final_point_)) {
          RCLCPP_INFO(logger_, "Current point is nearby the goal and complete navigation");
          current_navigation_msg_id_ = msg.id;
          usleep(2 * 1000 * 1000);
          notify_current_path_navigation_complete(true);
          return;
        }

        enter_state(NavigationState::PLANNING);

        // update current navigation id
        current_navigation_msg_id_ = msg.id;
        planning_path();
      } else if (current_state_ == NavigationState::NAVIGATING) {
        enter_state(NavigationState::PLANNING);
        stop_global_path_navigation();
        notify_current_path_navigation_complete(false);
        RCLCPP_INFO(logger_, "Stop P2P naviagtion due to a new naviagtion");

        nav_type_ = msg.nav_type;

        start_point_.x = current_point_.x;
        start_point_.y = current_point_.y;
        start_point_.angle = current_point_.angle;
        RCLCPP_INFO(logger_, "start point(%.2f,%.2f,%.2f)", start_point_.x, start_point_.y,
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
        RCLCPP_INFO(logger_, "Stop P2P naviagtion due to sub cmd");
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
        RCLCPP_INFO(logger_, "Stop P2P naviagtion due to amr exception");
      } else if (current_state_ == NavigationState::IDLE ||
                 current_state_ == NavigationState::PLANNING) {
        RCLCPP_INFO(logger_, "AMR_EXCEPTION error, current state is IDLE or PLANNING");
      }
      break;
    case NavigationMsg::ARRIVE_TAEGET:
      if (current_state_ == NavigationState::NAVIGATING) {
        local_path_planner_->stop_p2p_path_navigation();
        if (nav_type_ != (uint8_t)Navigation_Type::AE) {
          adjust_odom_after_navigation(final_point_, ignore_adjusting_goal_angle_);
        }
        enter_state(NavigationState::IDLE);
        stop_global_path_navigation();
        notify_current_path_navigation_complete(true);
        RCLCPP_INFO(logger_, "Stop P2P naviagtion due to arriving target position");
      }
      break;
    case NavigationMsg::UPDATE_NAVIGATION:
      if (current_state_ == NavigationState::NAVIGATING) {
        update_navigation();
        RCLCPP_INFO(logger_, "Update P2P global path and continue navigation");
      }
      break;
    default:
      break;
  }
}

void GlobalPathPlanner::stop_global_path_navigation() {
  is_doing_path_planner = false;
  ignore_adjusting_goal_angle_ = false;
  stop_publish_real_path();
  stop_navigation();
  destroy_path_planner_thread();
  destroy_timer();
  // TODO: this is bug, whey here is not executed?
  RCLCPP_DEBUG(logger_, "stop_global_path_navigation");
}

void GlobalPathPlanner::enter_state(NavigationState state) {
  RCLCPP_INFO(logger_, "enter_state old state:%s, new state:%s",
              state_to_string(current_state_).c_str(),
              state_to_string(state).c_str());
  current_state_ = state;
}

void GlobalPathPlanner::planning_path() {
  RCLCPP_INFO(logger_,
              "get navigation global path from start point(%.2f,%.2f,%.2f) to "
              "fianl point(%.2f,%.2f,%.2f)",
              start_point_.x, start_point_.y, start_point_.angle,
              final_point_.x, final_point_.y, final_point_.angle);

  if (developer_mode_) {
    usleep(10 * 1000 * 1000);
    RCLCPP_INFO(logger_, "wait for 10 seconds because current is developer mode");
  }

  // get narrow ino and send to algorithm
  // get nav path from algorithm, nav path is the path in world map
  std::vector<point_2d> path =
      get_navigation_global_path(start_point_, final_point_);

  // check global path is valid
  if (!is_valid_navigation_global_path(path)) {
    RCLCPP_ERROR(logger_, "navigation global path is not valid");
    enter_state(NavigationState::IDLE);
    stop_global_path_navigation();
    notify_current_path_navigation_complete(false);
    RCLCPP_INFO(logger_, "Stop P2P naviagtion due to invalid global path");
    return;
  }

  global_path_ = path;
  global_path_distance_ = compute_path_distance(path);
  print_navigation_global_path(path);

  // global path classification
  execute_path_list_.clear();
  path_classification(path, execute_path_list_);

  // start navigation
  uint32_t len = execute_path_list_.size();
  RCLCPP_INFO(logger_, "executing path size is %d", len);
  if (len == 1) {
    enter_state(NavigationState::NAVIGATING);
    reset_navigating_state();
    start_path_navigation_without_narrow_area(execute_path_list_);
  } else if (len > 1) {
    enter_state(NavigationState::NAVIGATING);
    reset_navigating_state();
    start_path_navigation_include_narrow_area(execute_path_list_);
  } else {
    RCLCPP_ERROR(logger_,
                 "navigation global path classification, the path list "
                 "size(%d) is error",
                 len);
    enter_state(NavigationState::IDLE);
    is_doing_path_planner = false;
    stop_global_path_navigation();
    notify_current_path_navigation_complete(false);
    RCLCPP_INFO(logger_, "Stop P2P naviagtion due to invalid gloabl path");
  }
}

bool GlobalPathPlanner::deviation_from_path(point_2d point) { return false; }

void GlobalPathPlanner::register_navigation_callback(
    navigation_completed_func_t cb) {
  RCLCPP_INFO(logger_, "register_navigation_callback");
  navigation_cb_.push_back(cb);
}

void GlobalPathPlanner::register_publish_real_path_callback(
    publish_real_path_func_t cb) {
  RCLCPP_INFO(logger_, "register_publish_real_path_callback");
  publish_real_path_cb_ = cb;
}

void GlobalPathPlanner::register_publish_backward_shape_path_callback(publish_local_path_func_t cb)
{
  RCLCPP_INFO(logger_, "register_publish_backward_shape_path_callback");
  publish_backward_shape_path_cb_ = cb;
}

void GlobalPathPlanner::notify_current_path_navigation_complete(
    bool is_arrive_target) {
  for (auto it : navigation_cb_) {
    it(current_navigation_msg_id_, is_arrive_target);
  }
}

bool GlobalPathPlanner::is_valid_navigation_global_path(
    std::vector<point_2d> &path) {
  if (path.size() < 2) {
    RCLCPP_WARN(logger_, "Invalid navigation global path size = %ld",
                path.size());
    return false;
  }
  // TODO:just for test
  if (path.size() > 10000) {
    RCLCPP_WARN(logger_, "Invalid navigation global path size = %ld",
                path.size());
    return false;
  }
  RCLCPP_INFO(logger_, "Valid navigation global path size = %ld", path.size());
  return true;
}

//TODO: this function must be exceuted in state machine thread
//otherwise there is a thread security issue
void GlobalPathPlanner::timer_update() {
  if (!is_doing_path_planner) {
    return;
  }

  point_2d current_point;
  std::vector<point_2d> current_execute;
  get_current_point(current_point);
  get_current_executing_path(current_execute);

  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_TIMER) &&
      is_out_of_path_range(current_point, current_execute)) {
    acquire_ondemand_lock();

    RCLCPP_INFO(logger_, "timer_update");

    std::vector<point_2d> correction_path =
        get_navigation_global_path(current_point, final_point_);
    global_path_ = correction_path;
    global_path_distance_ = compute_path_distance(correction_path);

    local_path_planner_->stop_p2p_path_navigation();
    usleep(2 * 1000 * 1000); // sleep 2s

    reset_navigating_state();
    execute_path_list_.clear();
    path_classification(correction_path, execute_path_list_);
    uint32_t len = execute_path_list_.size();
    RCLCPP_INFO(
        logger_,
        "Update global path(size=%d) from (%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f)",
        len, current_point.x, current_point.y, current_point.angle,
        final_point_.x, final_point_.y, final_point_.angle);
    adjust_angle_before_navigation(execute_path_list_);

    local_path_planner_->start_p2p_path_navigation(correction_path);
    release_ondemand_lock();
  }
}

void GlobalPathPlanner::ondemand_update(std::vector<point_2d> executing_path) {
  acquire_ondemand_lock();
  RCLCPP_INFO(logger_, "ondemand_update");
  local_path_planner_->pause_move();

  std::vector<point_2d> correction_point_list =
      get_navigation_global_path(current_point_, final_point_);

  // check new global path is valid
  if (!is_valid_navigation_global_path(correction_point_list)) {
    //TODO: Remove first and then change to configurable
    /*if (ondemand_update_again()) {
      RCLCPP_INFO(logger_, "Waiting for the next update of global path, even if current path is invalid");
      release_ondemand_lock();
      return;
    }*/
    RCLCPP_ERROR(logger_, "new global path is not valid");
    is_doing_path_planner = false;
    enter_state(NavigationState::IDLE);
    stop_global_path_navigation();
    notify_current_path_navigation_complete(false);
    RCLCPP_INFO(logger_, "Stop P2P naviagtion because new global path is invalid");
    release_ondemand_lock();
    return;
  }

  global_path_ = correction_point_list;
  global_path_distance_ = compute_path_distance(correction_point_list);

  local_path_planner_->stop_p2p_path_navigation();

  reset_navigating_state();
  execute_path_list_.clear();
  path_classification(correction_point_list, execute_path_list_);
  uint32_t len = execute_path_list_.size();
  RCLCPP_INFO(
      logger_,
      "Update global path(size=%d) from (%.2f,%.2f,%.2f) to (%.2f,%.2f,%.2f)",
      len, current_point_.x, current_point_.y, current_point_.angle,
      final_point_.x, final_point_.y, final_point_.angle);
  adjust_angle_before_navigation(execute_path_list_);

  local_path_planner_->start_p2p_path_navigation(correction_point_list);
  last_demand_update_time_ = rclcpp::Clock().now().seconds();
  release_ondemand_lock();
}

bool GlobalPathPlanner::arrive_final_target_point_scope(point_2d &current_point,
                                                        point_2d &final_point) {
  if (!is_doing_path_planner) {
    return false;
  }

  // arrive final target point of navigation
  double distance = point_distance(current_point, final_point);
  // if (distance < GOAL_SCOPE) {
  RCLCPP_INFO(logger_,
              "There is %f meter from current point(%.2f,%.2f,%.2f) to the "
              "target point(%.2f,%.2f,%.2f)",
              distance, current_point.x, current_point.y, current_point.angle,
              final_point.x, final_point.y, final_point.angle);
  //}
  if (distance < POSITION_TOLERANCE) {
    if (execute_path_list_.size() == 1) {
      RCLCPP_DEBUG(logger_, "path without narrow navigation finished!");
    } else {
      RCLCPP_INFO(logger_, "path include narrow navigation all finished!");
    }

    if (!arrived_goal) {
      arrived_goal = true;
      local_path_planner_->stop_moving();
      RCLCPP_INFO(logger_, "Arrived final goal and stop moving");
    }
    is_doing_path_planner = false;
    return true;
  }

  // the nearest point from current point to the global path is the final target
  // point
  uint32_t target_point_id = global_path_.size() - 1;
  uint32_t nearest_point_id = get_nearest_point_id(current_point, global_path_);
  if (nearest_point_id == target_point_id) {
    if (distance < POSITION_TOLERANCE) {
      if (!arrived_goal) {
        arrived_goal = true;
        local_path_planner_->stop_moving();
        RCLCPP_INFO(logger_, "Current is the nearest point to goal, stop navigation, dist=%.2f", distance);
      }
      is_doing_path_planner = false;
      return true;
    } else {
      if (!is_time_for_update()) {
        RCLCPP_DEBUG(logger_, "It is not time for the update yet");
        return false;
      }
      last_update_time_out_of_path_ = rclcpp::Clock().now().seconds();
      RCLCPP_INFO(logger_, "Update global path because robot maybe far away from the goal");
      request_update_navigation();
      return false;
    }
  }

  // update the global path when base is blocked
  // base is blocked when the pose is not changed for a long time
  if (confirm_base_block(current_point)) {
    break_emergency();
    if (close_target_point(nearest_point_id, target_point_id) && (distance < POSITION_TOLERANCE)) {
      if (!arrived_goal) {
        arrived_goal = true;
        local_path_planner_->stop_moving();
        RCLCPP_INFO(logger_, "Current is nearby the goal, stop navigation, dist=%.2f", distance);
      }
      is_doing_path_planner = false;
      return true;
    } else {
      if (!is_time_for_update()) {
        RCLCPP_DEBUG(logger_, "It is not time for the update yet");
        return false;
      }
      last_update_time_out_of_path_ = rclcpp::Clock().now().seconds();
      RCLCPP_INFO(logger_, "Update global path because robot can not find the best trajectory for a long time");
      request_update_navigation();
      return false;
    }
  }

  //stop navigation when when the pose is not changed for a very long time
  if (confirm_navigation_timeout()) {
    RCLCPP_INFO(logger_, "Request stop navigation because the base is blocked a very long time");
    is_doing_path_planner = false;
    request_stop_navigation();
    return false;
  }


  // ondemand update and check the current point is out of global path range
  std::vector<point_2d> executing_path;
  get_current_executing_path(executing_path);

  if (executing_path_is_p2p_ && (get_update_type() == UPDATE_TYPE_DEMAND) &&
      is_out_of_path_range(current_point, executing_path)) {
    if (!is_demand_to_update()) {
      RCLCPP_DEBUG(logger_, "is_demand_to_update is false");
      return false;
    }
    if (disable_global_path_update_) {
      RCLCPP_DEBUG(logger_, "Ignore update global path due to the current setting");
      return false;
    }
    if (!is_time_for_update()) {
      RCLCPP_DEBUG(logger_, "It is not time for the update yet");
      return false;
    }
    last_update_time_out_of_path_ = rclcpp::Clock().now().seconds();
    RCLCPP_INFO(logger_, "Update global path because robot is out of global path range");
    request_update_navigation();
  }
  return false;
}

void GlobalPathPlanner::get_current_executing_path(std::vector<point_2d>& path)
{
  int path_list_size = execute_path_list_.size();
  if (path_list_size != 1) {
    RCLCPP_ERROR(logger_, "Get current path failed because path list size is %d", path_list_size);
    return;
  }
  path = execute_path_list_.at(0);
}

void GlobalPathPlanner::create_path_planner_thread(
    const std::vector<std::vector<point_2d>> &path_list) {
  thread_running_ = true;
  auto fun = [this, &path_list]() -> void {
    for (auto path : path_list) {
      if (!thread_running_) {
        break;
      }
      execute_segement_navigation(path, executing_path_is_p2p_,
                                  executing_path_is_narrow_);
      wait_for_current_path_navigation_finished();
    }
  };
  thread_path_navigation_ = std::make_shared<std::thread>(fun);
  pthread_setname_np(thread_path_navigation_->native_handle(), thread_name_);
}

std::string GlobalPathPlanner::state_to_string(NavigationState state) {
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

void GlobalPathPlanner::print_navigation_global_path(vector<point_2d> path) {
  string str = "";

  uint32_t len = path.size();
  for (uint32_t i = 0; i < len; i++) {
    point_2d p = path[i];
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
    str.append(",");
  }
  RCLCPP_INFO(logger_, "navigation_global_path:%s", str.c_str());
  save_navigation_path(str);
}

void GlobalPathPlanner::stop_publish_real_path() {
  std::unique_lock<std::mutex> lk(mutex_);
  draw_real_path();
  real_path_.clear();
}

void GlobalPathPlanner::publish_real_path(point_2d &point) {
  std::unique_lock<std::mutex> lk(mutex_);
  RCLCPP_DEBUG(logger_, "publish_real_path, size=%ld,nav=%d", real_path_.size(),
               is_doing_path_planner);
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

  if (confirm_base_lost()) {
    RCLCPP_INFO(logger_, "Update the global path because robot losts the global path");
    request_update_navigation();
    real_path_.clear();
  }
}

void GlobalPathPlanner::draw_real_path() {
  magnification_ = 100; // magnification_ > 0

  src_ = Mat(480 * 5, 640 * 5, CV_8UC3, Scalar(255, 255, 255));
  src_.setTo(255);
  Scalar red = Scalar(0, 0, 255); // BGR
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

void GlobalPathPlanner::draw_global_path(std::vector<point_2d> &path) {
  Scalar green = Scalar(0, 255, 0); // BGR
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
    RCLCPP_DEBUG(logger_, "Draw_global_path on cost map(%.2f,%.2f)", start_x,
                 start_y);
    convert_to_image_point(start_x, start_y);
    convert_to_image_point(end_x, end_y);
    RCLCPP_DEBUG(logger_, "Draw_global_path(%.2f,%.2f)", start_x, start_y);
    Point start(start_x, start_y);
    Point end(end_x, end_y);

    draw_line(start, end, green);
  }
}

void GlobalPathPlanner::draw_line(Point start, Point end, Scalar color) {
  // Need to remove this line, otherwise build failed with recipe
  cv::line(src_, start, end, color, 1, 8);
}

/*             width
 *          __________x
 *         |   p      |
 * heigth  |    |-----|
 *       y |____|_____|
 */
void GlobalPathPlanner::convert_to_image_point(double &x, double &y) {
  double image_width = 5 * magnification_; // resolution * local_cost_map width
  double image_heigth =
      5 * magnification_; // resolution * local_cost_map heigth
  double tmp_x = x;
  double tmp_y = y;
  x = image_width - tmp_y;
  y = image_heigth - tmp_x;
}

void GlobalPathPlanner::magnification(double &x, double &y) {
  x = x * magnification_;
  y = y * magnification_;
}

void GlobalPathPlanner::generate_pose(double &x, double &y, double &z,
                                      geometry_msgs::msg::PoseStamped &pose) {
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

bool GlobalPathPlanner::confirm_base_block(point_2d &point) {
  // base is moving
  if (base_moving(point)) {
    base_stop_moving_duration_ = 0;
    navigation_timeout_duration_ = 0;
    RCLCPP_DEBUG(logger_, "base moving");
    return false;
  }

  //base stop moving
  base_stop_moving_duration_++;
  navigation_timeout_duration_++;

  RCLCPP_INFO(logger_, "confirm_base_block, point(%.2f,%.2f,%.2f), base_blocked_duration=%d, timeout=%d",
              point.x, point.y, point.angle, base_stop_moving_duration_, navigation_timeout_duration_);
  if (base_stop_moving_duration_ > BASE_BLOCK_THRESHOLD) {
    RCLCPP_INFO(logger_, "base_stop_moving_duration_=%d", base_stop_moving_duration_);
    base_stop_moving_duration_ = 0;
    return true;
  }
  return false;
}

bool GlobalPathPlanner::base_moving(point_2d &p) {
  bool res = false;
  if (fabs(p.x - last_point_.x) > ERROR_RANGE) {
    RCLCPP_DEBUG(logger_, "x change: %.2f,%.2f,%.2f", p.x , last_point_.x, fabs(p.x - last_point_.x) );
    res = true;
  } else if (fabs(p.y - last_point_.y) > ERROR_RANGE) {
    RCLCPP_DEBUG(logger_, "y change: %.2f,%.2f,%.2f", p.y , last_point_.y, fabs(p.y - last_point_.y) );
    res = true;
  } else if (fabs(p.angle - last_point_.angle) > ERROR_RANGE) {
    RCLCPP_DEBUG(logger_, "angle change: %.2f,%.2f,%.2f", p.angle , last_point_.angle, fabs(p.angle - last_point_.angle) );
    res = true;
  }
  last_point_.x = p.x;
  last_point_.y = p.y;
  last_point_.angle = p.angle;
  return res;
}

bool GlobalPathPlanner::confirm_base_lost() {
  double real_distance = compute_path_distance(real_path_);
  if ((real_distance > (global_path_distance_ * 2)) && (real_distance > BASE_BLOCK_DISTANCE_THRESHOLD)) {
    RCLCPP_INFO(logger_, "real_distance=%.2f, global_path_distance=%.2f", real_distance, global_path_distance_);
    return true;
  }
  return false;
}

double GlobalPathPlanner::compute_path_distance(std::vector<point_2d> &path) {
  double distance = 0;
  uint32_t size = path.size();

  for (uint32_t i = 0; i < size - 1; i++) {
    point_2d p1 = path[i];
    point_2d p2 = path[i + 1];
    double tmp = point_distance(p1, p2);
    distance += tmp;
  }
  return distance;
}

uint32_t GlobalPathPlanner::get_nearest_point_id(point_2d &point,
                                                 std::vector<point_2d> &path) {
  uint32_t len = path.size();
  double shortest_dist = 0;
  uint32_t nearest_point_id = 0;

  for (uint32_t i = 0; i < len; i++) {
    double dist = compute_dist(point, path[i]);
    if (shortest_dist == 0) {
      shortest_dist = dist;
      nearest_point_id = i;
    } else if (shortest_dist > dist) {
      shortest_dist = dist;
      nearest_point_id = i;
    }
  }

  uint32_t unpassed_point_count = len - nearest_point_id;
  if (unpassed_point_count < 10) {
    RCLCPP_INFO(logger_, "The point(%.2f,%.2f,%.2f) is nearest the point(id=%d), dist=%.2f, target_point_id=%d",
      point.x, point.y, point.angle, nearest_point_id, shortest_dist, len - 1);
  }
  return nearest_point_id;
}

double GlobalPathPlanner::compute_dist(point_2d &first_point,
                                       point_2d &second_point) {
  double delta_x = second_point.x - first_point.x;
  double delta_y = second_point.y - first_point.y;
  double dist = hypot(delta_x, delta_y);
  return dist;
}

bool GlobalPathPlanner::is_nearby(point_2d &start, point_2d &goal) {
  double dist = compute_dist(start, goal);
  if (dist < GOAL_SCOPE) {
    return true;
  }
  return false;
}

bool GlobalPathPlanner::close_target_point(uint32_t nearest, uint32_t target) {
  // close the target point, velocity is low
  if (target >= nearest) {
    uint32_t dist = target - nearest;
    if (dist <= LAST_POINT_THRESHOLD) {
      RCLCPP_DEBUG(logger_, "close the target point");
      return true;
    }
  }
  return false;
}

void GlobalPathPlanner::reset_navigating_state() {
  RCLCPP_INFO(logger_, "reset_navigating_state");
  is_doing_path_planner = true;
  arrived_goal = false;
  real_path_.clear();
}

void GlobalPathPlanner::break_emergency() {
  long now = rclcpp::Clock().now().seconds();
  long duration = now - last_time_;

  if (emergency_) {
    double backward_dist = compute_max_backward_distance();
    RCLCPP_INFO(logger_, "break_emergency, duration=%ld, backward_dist=%.2f",
                duration, backward_dist);
    narrow_path_planner_->retreat(backward_dist);
    last_time_ = now;
  }
}

void GlobalPathPlanner::request_update_navigation()
{
  RCLCPP_INFO(logger_, "request_update_navigation");
  NavigationMsg msg;
  msg.id = create_message_id();
  msg.type = NavigationMsg::UPDATE_NAVIGATION;
  send_message(msg);
}

void GlobalPathPlanner::update_navigation()
{
  std::vector<point_2d> executing_path;
  get_current_executing_path(executing_path);
  ondemand_update(executing_path);
}

double GlobalPathPlanner::compute_max_backward_distance()
{
  point_2d current_point;
  vector<point_2d> shape;
  double max_backward_dist = 0;

  get_current_point2(current_point);
  nav_msgs::msg::OccupancyGrid map = cost_map_generator_->getCostmap();
  double resolution = map.info.resolution;
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;
  uint32_t map_size = map.data.size();
  RCLCPP_INFO(logger_, "get_cost_map:w=%d,h=%d,size: %ld,origin(%.2f,%.2f)",
    width, height, map_size, origin_x, origin_y);

  convert_2d_point_from_world_map_to_cost_map(current_point, origin_x, origin_y);
  uint32_t p_x, p_y;
  get_cell_index(current_point.x, current_point.y, width, height, resolution, p_x, p_y);
  RCLCPP_INFO(logger_, "base point(%.2f,%.2f,%.2f) is (%d, %d)",
    current_point.x, current_point.y, current_point.angle, p_x, p_y);

  vector<coordinate> debug;

  while(true) {
    shape.clear();
    debug.clear();
    get_base_shape(current_point.x, current_point.y, current_point.angle, max_backward_dist, shape);
    bool risk = confirm_shape_invalid(shape, map, debug);
    if (risk) {
      if (max_backward_dist != 0) {
        max_backward_dist -= BREAK_INTERVAL_DISTANCE;
      }
      RCLCPP_INFO(logger_, "Max backward distance is %.2f", max_backward_dist);
      break;
    }

    max_backward_dist += BREAK_INTERVAL_DISTANCE;
    RCLCPP_INFO(logger_, "check max_backward_dist = %.2f", max_backward_dist);
    if (max_backward_dist >= BREAK_EMERGENCY_DISTANCE) {
      max_backward_dist = BREAK_EMERGENCY_DISTANCE;
      break;
    }
  }

  //debug
  //print_costmap(map, debug, p_x, p_y);

  publish_backward_shape_path(shape);
  return max_backward_dist;
}

void GlobalPathPlanner::get_base_shape(
  double px, double py, double pth, double dist, vector<point_2d>& shape)
{
  if (BASE_SHAPE_CIRCLE) {
    get_circle_shape(px, py, shape);
  } else {
    get_rect_shape(px, py, pth, dist, shape);
  }
}

void GlobalPathPlanner::get_circle_shape(
  double px, double py, vector<point_2d>& shape)
{
  double x,y;
  double sample_angle;
  double interval = M_PI * 2 / BREAK_BASE_SHAPE_SAMPLE_COUNT;
  for (uint32_t i = 0; i < BREAK_BASE_SHAPE_SAMPLE_COUNT; i++) {
    sample_angle = interval * i;
    x = px + BASE_SHAPE_CIRCLE_R * sin(sample_angle);
    y = py + BASE_SHAPE_CIRCLE_R * cos(sample_angle);
    point_2d p;
    p.x = x;
    p.y = y;
    shape.push_back(p);
  }
}

void GlobalPathPlanner::get_rect_shape(
  double px, double py, double pth, double dist, vector<point_2d>& shape)
{
  //robot tail is from point2 to point3
  double x2 = -(BASE_SHAPE_LENGTH + dist * 2) / 2;
  double y2 = BASE_SHAPE_WIDTH / 2;
  double x3 = -(BASE_SHAPE_LENGTH + dist * 2) / 2;
  double y3 = -BASE_SHAPE_WIDTH / 2;

  point_2d p2;
  convert_coordinate_from_base_2_map(x2, y2, px, py, pth, p2);
  point_2d p3;
  convert_coordinate_from_base_2_map(x3, y3, px, py, pth, p3);
  sample_base_shape_point(p2, p3, shape);
}

void GlobalPathPlanner::convert_coordinate_from_base_2_map(
  double x, double y, double px, double py, double pth, point_2d& p)
{
  p.x  = px + x * cos(pth) - y * sin(pth);
  p.y  = py + x * sin(pth) + y * cos(pth);
}

void GlobalPathPlanner::sample_base_shape_point(
  point_2d& start, point_2d& end, vector<point_2d>& shape)
{
  sample_point_count_ = 2;
  //compute the path of two points
  vector<point_2d> tmp;
  tmp.push_back(start);
  tmp.push_back(end);

  if (sample_point_count_ < (BREAK_BASE_SHAPE_SAMPLE_COUNT / 4)) {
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

void GlobalPathPlanner::compute_and_insert_point(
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

  if (sample_point_count_ < (BREAK_BASE_SHAPE_SAMPLE_COUNT / 4)) {
    RCLCPP_DEBUG(logger_, "sample_point_count_=%d, continue...", sample_point_count_);
    compute_and_insert_point(points);
  } else {
    RCLCPP_DEBUG(logger_, "sample_point_count_=%d, complete sample", sample_point_count_);
  }
}

void GlobalPathPlanner::compute_middle_point(
  point_2d& start, point_2d& end, point_2d& point)
{
  point.x = (start.x + end.x) / 2;
  point.y = (start.y + end.y) / 2;
}

//insert point before the index
void GlobalPathPlanner::insert_point(
  point_2d& point, vector<point_2d>& points, uint32_t index)
{
  points.insert(points.begin() + index, point);
}

uint32_t GlobalPathPlanner::get_insert_index(vector<point_2d>& points, point_2d& point)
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

bool GlobalPathPlanner::is_same_position(point_2d& p1, point_2d& p2)
{
  RCLCPP_DEBUG(logger_, "p1(%f,%f,%f), p2(%f,%f,%f)",
                 p1.x, p1.y, p1.angle, p2.x, p2.y, p2.angle);
  if ((p1.x == p2.x) && (p1.y == p2.y)) {
    return true;
  }
  return false;
}

void GlobalPathPlanner::get_current_point2(point_2d& current_point)
{
  if (get_current_point_cb_ != nullptr) {
      get_current_point_cb_(current_point);
    } else {
      RCLCPP_ERROR(logger_, "get_current_point_cb_ is nullptr");
    }
}

bool GlobalPathPlanner::confirm_shape_invalid(
  vector<point_2d>& shape, nav_msgs::msg::OccupancyGrid& map, vector<coordinate>& debug)
{
  double resolution = map.info.resolution;
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  uint32_t map_size = map.data.size();

  for (uint32_t i = 0; i < shape.size(); i++) {
    point_2d p = shape[i];
    uint32_t cell_x, cell_y;
    bool res = get_cell_index(p.x, p.y, width, height, resolution, cell_x, cell_y);

    coordinate o;
    o.x = cell_x;
    o.y = cell_y;
    debug.push_back(o);

    if (!res) {
      RCLCPP_INFO(logger_, "point(%.2f,%.2f)(%d,%d) is invalid", p.x, p.y, cell_x, cell_y);
      return true;
    }

    uint32_t index = cell_y * width + cell_x;
    if (index >= map_size) {
      RCLCPP_INFO(logger_, "point(%.2f,%.2f)(%d,%d) is out of map, index=%d",
                  index, p.x, p.y, cell_x, cell_y);
      return true;
    }

    int8_t data = map.data[index];
    RCLCPP_DEBUG(logger_, "p(%d,%d), data=%d", cell_x, cell_y, data);
    if (is_obstacle(data)) {
      RCLCPP_INFO(logger_, "point(%.2f,%.2f)(%d, %d) is within obstacle(%d)",
                  p.x, p.y, cell_x, cell_y, index);
      return true;
    }
  }

  RCLCPP_DEBUG(logger_, "shape is not within obstacle");
  return false;
}

void GlobalPathPlanner::convert_2d_point_from_world_map_to_cost_map(point_2d& point, double origin_x,
                                                                   double origin_y)
{
  double x = point.x;
  double y = point.y;

  // transfor point from world map to cost map
  point.x = x - origin_x;
  point.y = y - origin_y;

  RCLCPP_DEBUG(logger_, "Convert to position(%.2f, %.2f, %.2f) on image map", point.x, point.y,
               point.angle);
}

bool GlobalPathPlanner::get_cell_index(
  double px, double py, uint32_t width, uint32_t height, double resolution, uint32_t& cell_x, uint32_t& cell_y)
{
  if ((px < 0) || (py < 0)) {
    return true;
  }

  cell_x = (uint32_t)(px / resolution);
  cell_y = (uint32_t)(py / resolution);

  if ((cell_x < width) && (cell_y < height)) {
    RCLCPP_DEBUG(logger_, "get_cell_index(%d, %d)", cell_x, cell_y);
    return true;
  }
  return false;
}

bool GlobalPathPlanner::is_obstacle(const int8_t value)
{
  if (value >= COSTMAP_OBSTACLE) {
    return true;
  } else {
    return false;
  }
}

void GlobalPathPlanner::publish_backward_shape_path(vector<point_2d>& shape)
{
  nav_msgs::msg::OccupancyGrid map = cost_map_generator_->getCostmap();
  double origin_x = map.info.origin.position.x;
  double origin_y = map.info.origin.position.y;

  if (publish_backward_shape_path_cb_ != nullptr) {
    publish_backward_shape_path_cb_(shape, origin_x, origin_y);
  } else {
    RCLCPP_ERROR(logger_, "publish_backward_shape_path_cb_ is nullptr");
  }

  RCLCPP_INFO(logger_, "Publish local shape path(size=%ld) to rviz", shape.size());
}

void GlobalPathPlanner::print_costmap(nav_msgs::msg::OccupancyGrid& map,
 vector<coordinate>& shape, uint32_t px, uint32_t py)
{
  uint32_t width = map.info.width;
  uint32_t height = map.info.height;
  for (uint32_t j = 0; j < height; j++) {
    std::string str = "";
    for (uint32_t i = 0; i < width; i++) {
      int8_t data = map.data[j * width + i];
      if (is_shape(i,j,shape,px,py)) {
        str.append("X");
      } else if (data == -1) {
        str.append("U");
      } else if (data == 100) {
        str.append("O");
      } else if (data == 0) {
        str.append("F");
      } else {
        str.append("#");
      }
    }
    RCLCPP_INFO(logger_, "%s", str.c_str());
  }
}

bool GlobalPathPlanner::is_shape(uint32_t i, uint32_t j,
 vector<coordinate>& shape, uint32_t px, uint32_t py)
{
  if ((px == i) && (py == j)) {
    return true;
  }
  for(uint32_t m = 0; m < shape.size(); m++) {
    if ((i == shape[m].x) && (j == shape[m].y)) {
      return true;
    }
  }
  return false;
}

bool GlobalPathPlanner::ondemand_update_again()
{
  if (update_global_path_count_ < UPDATE_GLOBAL_PATH_THRESHOLD) {
    update_global_path_count_++;
    return true;
  }
  update_global_path_count_ = 0;
  return false;
}

bool GlobalPathPlanner::confirm_navigation_timeout()
{
  if (navigation_timeout_duration_ > NAVIGATION_TIMEOUT_THRESHOLD) {
    navigation_timeout_duration_ = 0;
    return true;
  }

  if ((navigation_timeout_duration_ != 0) && (navigation_timeout_duration_ % 50 == 0)) {
    RCLCPP_INFO(logger_, "=========Base is blocked more than %d s===========",
                navigation_timeout_duration_/5);
  }
  return false;
}

bool GlobalPathPlanner::is_time_for_update()
{
  long now = rclcpp::Clock().now().seconds();
  long duration = now - last_update_time_out_of_path_;
  if (duration > UPDATE_PATH_INTERVAL_DURATION) {
    return true;
  }
  return false;
}

bool GlobalPathPlanner::confirm_goal_valid(point_2d &goal) {
  auto global_costmap = cost_map_generator_->getCostmap();
  origin_x = global_costmap.info.origin.position.x;
  origin_y = global_costmap.info.origin.position.y;
  double resolution = global_costmap.info.resolution;
  double width = global_costmap.info.width;
  double height = global_costmap.info.height;

  point_2d tmp_goal;
  tmp_goal.x = goal.x;
  tmp_goal.y = goal.y;
  tmp_goal.angle = goal.angle;
  convert_2d_point_from_world_map_to_cost_map(tmp_goal, origin_x, origin_y);

  double map_width = resolution * width;
  double map_height = resolution * height;
  if ((tmp_goal.x > map_width) || (tmp_goal.y > map_height) ||
      (tmp_goal.x <= 0) || (tmp_goal.y <= 0)) {
    RCLCPP_ERROR(logger_, "goal(%.2f, %.2f, %.2f) is not within map",
                 tmp_goal.x, tmp_goal.y, tmp_goal.angle);
    return false;
  }

  if (!manager_->is_valid(goal)) {
    RCLCPP_ERROR(logger_, "goal(%.2f, %.2f, %.2f) is invalid point",
                 goal.x, goal.y, goal.angle);
    return false;
  }

  return true;
}
}  // namespace navigation_manager
}  // namespace qrb
