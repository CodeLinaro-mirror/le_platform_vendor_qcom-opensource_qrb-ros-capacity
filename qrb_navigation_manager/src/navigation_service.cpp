/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include <string.h>
#include <pthread.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <utility>

#include "navigation_service.hpp"

namespace qrb {
namespace navigation_manager {

NavigationService::NavigationService(std::string &local_conf_path,
                                     std::string &global_conf_path)
    : local_conf_path_(local_conf_path), global_conf_path_(global_conf_path) {
  init();
}

NavigationService::~NavigationService() {}

uint32_t NavigationService::add_waypoint(point_2d &point) {
  RCLCPP_INFO(logger_, "add_waypoint(%.2f,%.2f,%.2f)", point.x, point.y,
              point.angle);
  return manager_->add_waypoint(point);
}

bool NavigationService::remove_waypoint(uint32_t id) {
  RCLCPP_INFO(logger_, "remove_waypoint=%d", id);
  return manager_->remove_waypoint(id);
}

bool NavigationService::get_waypoint_id_list(std::vector<uint32_t> &list) {
  RCLCPP_INFO(logger_, "get_waypoint_id_list=%d", list.size());
  return manager_->get_waypoint_id_list(list);
}

bool NavigationService::get_waypoint(uint32_t id, point_2d &point) {
  RCLCPP_INFO(logger_, "get_waypoint=%d", id);
  return manager_->get_waypoint(id, point);
}

bool NavigationService::add_virtual_path(uint32_t id,
                                         std::vector<uint32_t> &ids) {
  RCLCPP_INFO(logger_, "add_virtual_path=%d", id);
  return manager_->add_virtual_path(id, ids);
}

bool NavigationService::remove_virtual_path(uint32_t id,
                                            std::vector<uint32_t> &ids) {
  RCLCPP_INFO(logger_, "remove_virtual_path=%d", id);
  return manager_->remove_virtual_path(id, ids);
}

bool NavigationService::get_virtual_path(uint32_t id,
                                         std::vector<uint32_t> &ids) {
  RCLCPP_INFO(logger_, "get_virtual_path=%d", id);
  return manager_->get_virtual_path(id, ids);
}

uint32_t NavigationService::add_target_waypoint(point_2d &point) {
  RCLCPP_INFO(logger_, "add_target_waypoint(%.2f,%.2f,%.2f)", point.x, point.y,
              point.angle);
  return 0;//manager_->add_target_waypoint(point);
}

void NavigationService::set_bypassing_obstacle(bool val) {
  RCLCPP_INFO(logger_, "set_bypassing_obstacle(%d)", val);
  manager_->set_bypassing_obstacle(val);

  // TODO:add new qrb_ros_navigation_msgs to change this setting
  global_path_planner_->set_global_path_update_flag(val);
}

bool NavigationService::remove_waypoint_and_virtual_path() {
  RCLCPP_INFO(logger_, "remove_waypoint_and_virtual_path");
  return manager_->remove_waypoint_and_virtual_path();
}

void NavigationService::handle_amr_exception(bool exception) {
  RCLCPP_INFO(logger_, "handle_amr_exception=%d", exception);
  global_path_planner_->handle_amr_exception(exception);
  follow_path_planner_->handle_amr_exception(exception);
}

void NavigationService::handle_emergency(bool enter) {
  RCLCPP_INFO(logger_, "handle_emergency=%d", enter);
  global_path_planner_->handle_emergency(enter);
}

void NavigationService::set_developer_mode(bool val) {
  RCLCPP_INFO(logger_, "set_developer_mode=%d", val);
  global_path_planner_->set_developer_mode(val);
}

void NavigationService::request_pause_follow_path() {
  RCLCPP_INFO(logger_, "request_pause_follow_path");
  follow_path_planner_->request_pause_follow_path();
}

void NavigationService::request_resume_follow_path() {
  RCLCPP_INFO(logger_, "request_resume_follow_path");
  follow_path_planner_->request_resume_follow_path();
}

uint64_t NavigationService::request_follow_path(Path path) {
  RCLCPP_INFO(logger_, "request_pid_follow_path");
  return follow_path_planner_->request_pid_follow_path(path);
}

uint64_t NavigationService::request_follow_path(uint32_t goal,
                                                std::vector<uint32_t> &passing_ids) {
  RCLCPP_INFO(logger_, "request_waypoint_follow_path");
  return follow_path_planner_->request_waypoint_follow_path(goal, passing_ids);
}

uint32_t NavigationService::get_passing_waypoint_id(point_2d &current_point) {
  return follow_path_planner_->get_passing_waypoint_id(current_point);
}

bool NavigationService::request_stop_follow_path_navigation() {
  RCLCPP_INFO(logger_, "request_stop_follow_path_navigation");
  return follow_path_planner_->request_stop_navigation(false);
}

bool NavigationService::request_stop_p2p_navigation() {
  RCLCPP_INFO(logger_, "request_stop_p2p_navigation");
  return global_path_planner_->request_stop_navigation();
}

void NavigationService::register_navigation_callback(
    navigation_completed_func_t cb) {
  global_path_planner_->register_navigation_callback(cb);
  follow_path_planner_->register_navigation_callback(cb);
}

bool NavigationService::update_current_pose(PoseStamped &pose) {
  RCLCPP_DEBUG(logger_, "update_current_pose");
  global_path_planner_->update_current_pose(pose);
  follow_path_planner_->update_current_pose(pose);
  return true;
}

uint64_t
NavigationService::request_navigation(geometry_msgs::msg::PoseStamped &pose1,
                                      geometry_msgs::msg::PoseStamped &pose2,
                                      uint8_t type) {
  RCLCPP_INFO(logger_, "request_navigation");
  return global_path_planner_->request_navigation(pose1, pose2, type);
}

uint64_t
NavigationService::request_qrb_navigation(geometry_msgs::msg::PoseStamped &pose1,
                                      point_2d &goal,
                                      uint8_t type) {
  RCLCPP_INFO(logger_, "request_qrb_navigation");
  return global_path_planner_->request_qrb_navigation(pose1, goal, type);
}

void NavigationService::register_publish_real_path_callback(
    publish_real_path_func_t cb) {
  global_path_planner_->register_publish_real_path_callback(cb);
  follow_path_planner_->register_publish_real_path_callback(cb);
}

void NavigationService::register_publish_global_path_callback(
    publish_global_path_func_t cb) {
  global_path_planner_->register_publish_global_path_callback(cb);
  follow_path_planner_->register_publish_global_path_callback(cb);
}

void NavigationService::register_publish_local_path_callback(
    publish_local_path_func_t cb) {
  local_path_planner_->register_publish_local_path_callback(cb);
}

void NavigationService::register_publish_local_shape_path_callback(
    publish_local_path_func_t cb) {
  local_path_planner_->register_publish_local_shape_path_callback(cb);
}

void NavigationService::register_publish_backward_shape_path_callback(publish_local_path_func_t cb)
{
  global_path_planner_->register_publish_backward_shape_path_callback(cb);
}

void NavigationService::register_publish_twist_callback(
    publish_twist_func_t cb) {
  local_path_planner_->register_publish_twist_callback(cb);
  twist_client_->register_publish_twist_callback(cb);
  follow_path_planner_->register_publish_twist_callback(cb);
}

void NavigationService::register_publish_uninterruptable_twist_callback(publish_uninterruptable_twist_func_t cb)
{
  twist_client_->register_publish_uninterruptable_twist_callback(cb);
}

void NavigationService::register_get_current_point_callback(
    get_current_point_func_t cb) {
  twist_client_->register_get_current_point_callback(cb);
  global_path_planner_->register_get_current_point_callback(cb);
}

void NavigationService::register_get_robot_velocity_callback(
    get_robot_velocity_func_t cb) {
  // Don't add RCLCPP_INFO log in register_**** function, otherwise it will
  // crash
  local_path_planner_->register_get_robot_velocity_callback(cb);
  follow_path_planner_->register_get_robot_velocity_callback(cb);
}

void NavigationService::add_node(
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> &executor) {
  RCLCPP_INFO(logger_, "add cost map node");
  executor->add_node(local_cost_map_generator_);
  executor->add_node(global_cost_map_generator_);
  executor->add_node(global_static_cost_map_generator_);
}

bool NavigationService::compute_follow_path(bool use_start, uint32_t start,
                                            uint32_t goal,
                                            std::vector<uint32_t> &list,
                                            std::vector<point_2d> &point_list) {
  RCLCPP_INFO(logger_, "compute_follow_path");
  return follow_path_planner_->compute_follow_path(use_start, start, goal, list,
                                                   point_list);
}

bool NavigationService::compute_follow_path(bool use_start, uint32_t start,
                                            uint32_t goal,
                                            std::vector<uint32_t> &passing_ids,
                                            std::vector<uint32_t> &list,
                                            std::vector<point_2d> &point_list) {
  RCLCPP_INFO(logger_, "compute_follow_path(passing waypoint)");
  return follow_path_planner_->compute_follow_path(
      use_start, start, goal, passing_ids, list, point_list);
}

bool NavigationService::compute_p2p_path(bool use_start,
                                         geometry_msgs::msg::PoseStamped &start,
                                         geometry_msgs::msg::PoseStamped &goal,
                                         nav_msgs::msg::Path &path) {
  RCLCPP_INFO(logger_, "compute_p2p_path");
  return global_path_planner_->compute_p2p_path(use_start, start, goal, path);
}

void NavigationService::init() {
  RCLCPP_INFO(logger_, "init_nodes, local_conf_path_=%s, global_conf_path_=%s",
              local_conf_path_.c_str(), global_conf_path_.c_str());
  if (local_conf_path_ == "" || global_conf_path_ == "") {
    RCLCPP_INFO(logger_, "init_nodes failed because of no set the conf path");
    return;
  }

  algorithm_ = std::shared_ptr<NavPlanner>(new NavPlanner());

  twist_client_ = std::shared_ptr<ReducedTwistServiceClient>(
      new ReducedTwistServiceClient());

  robot_ctrl_ = std::shared_ptr<PidController>(new PidController());

  local_cost_map_generator_ = std::shared_ptr<CostMap2DROS>(
      new CostMap2DROS(local_conf_path_, (std::string) "local_costmap"));

  global_cost_map_generator_ = std::shared_ptr<CostMap2DROS>(
      new CostMap2DROS(global_conf_path_, (std::string) "global_costmap"));

  global_static_cost_map_generator_ =
      std::shared_ptr<CostMap2DROS>(new CostMap2DROS(
          global_conf_path_, (std::string) "global_static_costmap"));

  manager_ = std::shared_ptr<VirtualPathManager>(
      new VirtualPathManager(global_cost_map_generator_));

  mannual_marker_ = std::shared_ptr<MannualMarker>(new MannualMarker());

  narrow_path_planner_ =
      std::shared_ptr<NarrowPathPlanner>(new NarrowPathPlanner(twist_client_));

  local_path_planner_ = std::shared_ptr<LocalPathPlanner>(
      new LocalPathPlanner(local_cost_map_generator_));

  global_path_planner_ =
      std::shared_ptr<GlobalPathPlanner>(new GlobalPathPlanner(
          narrow_path_planner_, local_path_planner_, mannual_marker_,
          algorithm_, global_cost_map_generator_, manager_));

  follow_path_planner_ =
      std::shared_ptr<FollowPathPlanner>(new FollowPathPlanner(
          narrow_path_planner_, local_path_planner_, mannual_marker_,
          algorithm_, global_cost_map_generator_, manager_, robot_ctrl_));
}
} // namespace navigation_manager
} // namespace qrb
