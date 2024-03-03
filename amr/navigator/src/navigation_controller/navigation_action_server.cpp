/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "navigation_controller/navigation_action_server.hpp"

constexpr char const* node_name = "navigation_action_server";
constexpr char const* action_name = "p2p";

namespace navigator
{
NavigationActionServer::NavigationActionServer(
  std::shared_ptr<GlobalPathPlanner> & planner
  ) : Node(node_name), global_path_planner_(planner)
{
  RCLCPP_INFO(this->get_logger(), "Creating");
  init_server();

  navigation_callback_ = [&](uint64_t request_id, bool result) {
    receive_navigation_callback(request_id, result);
  };
  global_path_planner_->register_navigation_callback(navigation_callback_);
}

NavigationActionServer::~NavigationActionServer()
{
  RCLCPP_INFO(this->get_logger(), "Destroying");
}

void NavigationActionServer::init_server()
{
  using namespace std::placeholders;

  action_server_ptr_ = rclcpp_action::create_server<Navigate>(
      this, action_name, std::bind(&NavigationActionServer::handle_goal, this, _1, _2),
      std::bind(&NavigationActionServer::handle_cancel, this, _1),
      std::bind(&NavigationActionServer::handle_accepted, this, _1));


  rviz_subscriber_ = this->create_subscription<Pose>(
      "goal_pose", 10, std::bind(&NavigationActionServer::receive_rviz_goal, this, _1));
}

rclcpp_action::GoalResponse NavigationActionServer::handle_goal(
    const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const Navigate::Goal> goal)
{
  Pose goal_pose = goal->pose;
  uint8_t type = (uint8_t)Navigation_Type::P2P;
  char nav_type =  goal->behavior_tree.c_str()[0];
  RCLCPP_INFO(this->get_logger(), "nav_type: %d", nav_type);
  if ('A' == nav_type) {
    type = (uint8_t)Navigation_Type::AE;
    RCLCPP_INFO(this->get_logger(), "Start P2P navigation from auto mapping2");
  } else {
    RCLCPP_INFO(this->get_logger(), "Start P2P navigation from amr controller");
  }

  if (global_path_planner_ !=  nullptr) {
    uint64_t request_id = global_path_planner_->request_navigation(current_pose_, goal_pose, type);
    if (request_id != 0) {
      RCLCPP_INFO(this->get_logger(), "request_navigation, request_id: %ld", request_id);
      request_id_map_.insert(std::pair<rclcpp_action::GoalUUID, uint64_t>(uuid, request_id));
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    } else {
      RCLCPP_INFO(this->get_logger(), "request_navigation failed");
    }
  }
  return rclcpp_action::GoalResponse::REJECT;
}

rclcpp_action::CancelResponse
NavigationActionServer::handle_cancel(const std::shared_ptr<GoalHandleNavigate> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");

  if (global_path_planner_ !=  nullptr) {
    if (global_path_planner_->request_stop_navigation()) {
      return rclcpp_action::CancelResponse::ACCEPT;
    }
  }
  return rclcpp_action::CancelResponse::REJECT;
}

void NavigationActionServer::handle_accepted(const std::shared_ptr<GoalHandleNavigate> goal_handle)
{
  RCLCPP_INFO(this->get_logger(), "handle accepted");

  rclcpp_action::GoalUUID goal_id = goal_handle->get_goal_id();
  uint64_t request_id = request_id_map_[goal_id];
  handle_map_.insert(
      std::pair<uint64_t, std::shared_ptr<GoalHandleNavigate>>(request_id, goal_handle));
}

void NavigationActionServer::parse_goal_to_pose()
{
}

void NavigationActionServer::update_current_pose(Pose pose)
{
  RCLCPP_DEBUG(this->get_logger(), "update_current_pose");

  if (!is_pose_changed(pose)) {
    RCLCPP_INFO(this->get_logger(), "pose is not change");
    return;
  }

  // feedback
  auto feedback = std::make_shared<Navigate::Feedback>();
  feedback->current_pose = pose;

  std::shared_ptr<GoalHandleNavigate> handle;

  for (auto it : handle_map_) {
    handle = it.second;
    if (handle != nullptr && !(handle->is_canceling())) {
      handle->publish_feedback(feedback);
      RCLCPP_DEBUG(this->get_logger(), "feedback x:%f, y:%f", pose.pose.position.x, pose.pose.position.y);
    }
  }

  //update pose
  global_path_planner_->update_current_pose(pose);
}

bool NavigationActionServer::is_pose_changed(Pose pose)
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

void NavigationActionServer::receive_navigation_callback(uint64_t request_id, bool result)
{
  RCLCPP_INFO(this->get_logger(), "receive_navigation_callback request_id:%ld, result:%d", request_id, result);
  if (!rclcpp::ok()) {
    return;
  }

  std::shared_ptr<GoalHandleNavigate> handle = handle_map_[request_id];

  auto action_result = std::make_shared<Navigate::Result>();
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

void NavigationActionServer::receive_rviz_goal(const Pose::SharedPtr pose)
{
  RCLCPP_INFO(this->get_logger(), "Start P2P navigation from rviz");

  RCLCPP_INFO(this->get_logger(), "goal pose:(%f, %f, %f), orientation:(%f, %f, %f, %f)",
              pose->pose.position.x, pose->pose.position.y, pose->pose.position.z,
              pose->pose.orientation.x, pose->pose.orientation.y,
              pose->pose.orientation.z, pose->pose.orientation.w);

  Pose goal_pose;
  goal_pose.pose.position.x = pose->pose.position.x;
  goal_pose.pose.position.y = pose->pose.position.y;
  goal_pose.pose.position.z = pose->pose.position.z;
  goal_pose.pose.orientation.x = pose->pose.orientation.x;
  goal_pose.pose.orientation.y = pose->pose.orientation.y;
  goal_pose.pose.orientation.z = pose->pose.orientation.z;
  goal_pose.pose.orientation.w = pose->pose.orientation.w;


  if (global_path_planner_ !=  nullptr) {
    uint64_t request_id = global_path_planner_->request_navigation(current_pose_, goal_pose, (uint8_t)Navigation_Type::P2P);
    if (request_id != 0) {
      RCLCPP_INFO(this->get_logger(), "request_navigation, request_id: %ld", request_id);
    } else {
      RCLCPP_INFO(this->get_logger(), "request_navigation failed");
    }
  }
}

}  // namespace navigator