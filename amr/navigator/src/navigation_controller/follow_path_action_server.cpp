/*
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/follow_path_action_server.hpp"

constexpr char const* node_name = "follow_path_action_server";
constexpr char const* action_name = "followpath";

namespace navigator
{
using namespace std::placeholders;

FollowPathActionServer::FollowPathActionServer(std::shared_ptr<FollowPathPlanner> & planner)
  : Node(node_name), follow_path_planner_(planner)
{
  RCLCPP_INFO(this->get_logger(), "Creating");
  init_server();

  navigation_callback_ = [&](uint64_t request_id, bool result) {
    receive_navigation_callback(request_id, result);
  };
  follow_path_planner_->register_navigation_callback(navigation_callback_);
}

FollowPathActionServer::~FollowPathActionServer()
{
  RCLCPP_INFO(this->get_logger(), "Destroying");
}

void FollowPathActionServer::init_server()
{
  action_server_ptr_ = rclcpp_action::create_server<FollowPath>(
      this, action_name, std::bind(&FollowPathActionServer::handle_goal, this, _1, _2),
      std::bind(&FollowPathActionServer::handle_cancel, this, _1),
      std::bind(&FollowPathActionServer::handle_accepted, this, _1));
}

rclcpp_action::GoalResponse FollowPathActionServer::handle_goal(
    const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const FollowPath::Goal> goal)
{
  RCLCPP_INFO(this->get_logger(), "Received goal request");
  (void)uuid;
  nav_msgs::msg::Path path = goal->path;

  if (follow_path_planner_ !=  nullptr) {
    uint64_t request_id = follow_path_planner_->request_follow_path(path);
    if (request_id != 0) {
      RCLCPP_INFO(this->get_logger(), "request follow path, request_id: %ld", request_id);
      request_id_map_.insert(std::pair<rclcpp_action::GoalUUID, uint64_t>(uuid, request_id));
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }
  }
  return rclcpp_action::GoalResponse::REJECT;
}

rclcpp_action::CancelResponse
FollowPathActionServer::handle_cancel(const std::shared_ptr<GoalHandleFollow> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
  (void)goal_handle;

  if (follow_path_planner_ != nullptr) {
     follow_path_planner_->request_stop_navigation();
     return rclcpp_action::CancelResponse::ACCEPT;
  }
  return rclcpp_action::CancelResponse::REJECT;
}

void FollowPathActionServer::handle_accepted(const std::shared_ptr<GoalHandleFollow> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "handle accepted");
  server_global_handle_ = goal_handle;

  rclcpp_action::GoalUUID goal_id = goal_handle->get_goal_id();
  uint64_t request_id = request_id_map_[goal_id];
  handle_map_.insert(
      std::pair<uint64_t, std::shared_ptr<GoalHandleFollow>>(request_id, goal_handle));
}

void FollowPathActionServer::update_current_pose(Pose& pose)
{
  RCLCPP_DEBUG(this->get_logger(), "update_current_pose");
  if (!is_pose_changed(pose)) {
    RCLCPP_INFO(this->get_logger(), "Ingore pose update due to no update");
    return;
  }

  bool is_finish = follow_path_planner_->update_current_pose(pose);
  if (!is_finish) {
    RCLCPP_DEBUG(this->get_logger(), "Ingore reponse due to not reaching the target point");
    return;
  }

  if (server_global_handle_ == nullptr) {
    RCLCPP_WARN(this->get_logger(), "server global handle is nullptr");
    return;
  }

  auto result = std::make_shared<FollowPath::Result>();
  if (server_global_handle_->is_canceling()) {
    server_global_handle_->canceled(result);
    server_global_handle_ = nullptr;
    RCLCPP_INFO(this->get_logger(), "FollowPath Goal canceled");
    return;
  }

  if (rclcpp::ok()) {
    server_global_handle_->succeed(result);
    server_global_handle_ = nullptr;
    RCLCPP_INFO(this->get_logger(), "Goal succeeded");
  }
}

bool FollowPathActionServer::is_pose_changed(Pose& pose)
{
  bool is_changed = true;
  if (current_pose_.pose.position.x == pose.pose.position.x &&
      current_pose_.pose.position.y == pose.pose.position.y &&
      current_pose_.pose.position.z == pose.pose.position.z &&
      current_pose_.pose.orientation.x == pose.pose.orientation.x &&
      current_pose_.pose.orientation.y == pose.pose.orientation.y &&
      current_pose_.pose.orientation.z == pose.pose.orientation.z &&
      current_pose_.pose.orientation.w == pose.pose.orientation.w) {
    is_changed = false;
  }

  current_pose_.pose.position.x = pose.pose.position.x;
  current_pose_.pose.position.y = pose.pose.position.y;
  current_pose_.pose.position.z = pose.pose.position.z;
  current_pose_.pose.orientation.x = pose.pose.orientation.x;
  current_pose_.pose.orientation.y = pose.pose.orientation.y;
  current_pose_.pose.orientation.z = pose.pose.orientation.z;
  current_pose_.pose.orientation.w = pose.pose.orientation.w;
  current_pose_.header.stamp = pose.header.stamp;
  current_pose_.header.frame_id = pose.header.frame_id;

  return is_changed;
}

void FollowPathActionServer::receive_navigation_callback(uint64_t request_id, bool result)
{
  RCLCPP_INFO(this->get_logger(),
      "receive_navigation_callback request_id:%ld, %d", request_id, result);
  if (!rclcpp::ok()) {
    return;
  }

  std::shared_ptr<GoalHandleFollow> handle = handle_map_[request_id];

  auto action_result = std::make_shared<FollowPath::Result>();
  if (handle == nullptr) {
    RCLCPP_INFO(this->get_logger(), "server global handle is nullptr");
    return;
  }

  if (result) {
    handle->succeed(action_result);
    RCLCPP_INFO(this->get_logger(), "Goal succeeded");
  } else {
    if (handle->is_canceling()) {
      handle->canceled(action_result);
      RCLCPP_INFO(this->get_logger(), "Goal canceled");
    } else {
      handle->abort(action_result);
      RCLCPP_INFO(this->get_logger(), "Goal abort");
    }
  }

  request_id_map_.erase(handle->get_goal_id());
  handle_map_.erase(request_id);

  handle = nullptr;
}

}  // namespace navigator