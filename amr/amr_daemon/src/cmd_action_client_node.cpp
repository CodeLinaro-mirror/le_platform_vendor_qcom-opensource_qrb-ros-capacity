/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_daemon/cmd_action_client_node.hpp"

constexpr char const * node_name = "cmd_action_client";
constexpr char const * action_name = "cmd";

namespace amr_daemon
{
using namespace std::placeholders;

CmdActionClientNode::CmdActionClientNode() : Node(node_name)
{
  RCLCPP_INFO(this->get_logger(), "Creating");
  init_client();

}

CmdActionClientNode::~CmdActionClientNode()
{
  RCLCPP_INFO(this->get_logger(), "Destroying");
}

void CmdActionClientNode::register_send_cmd_result_callback(command_status_completed_func_t cb)
{
  RCLCPP_INFO(this->get_logger(), "register_send_cmd_result_callback");
  send_cmd_result_cb_ = cb;
}

void CmdActionClientNode::register_commond_status_callback(command_status_completed_func_t cb)
{
  RCLCPP_INFO(this->get_logger(), "register_commond_status_callback");
  amr_cmd_status_cb_ = cb;
}

void CmdActionClientNode::handle_command(
    uint64_t request_id, uint8_t command_id, Pose& pose, Path& path)
{
  wait_for_service();

  auto goal_msg = CmdAction::Goal();
  goal_msg.command = command_id;

  if (command_id == (uint8_t)amr_daemon::Command::P2PNav) {
    goal_msg.goal = pose;
  } else if (command_id == (uint8_t)amr_daemon::Command::FollowPath) {
    goal_msg.path = path;
  }
  current_cmd_ = command_id;
  current_request_id_ = request_id;

  auto send_goal_options = rclcpp_action::Client<CmdAction>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    std::bind(&CmdActionClientNode::goal_response_callback, this, _1);
  send_goal_options.feedback_callback =
    std::bind(&CmdActionClientNode::feedback_callback, this, _1, _2);
  send_goal_options.result_callback =
    std::bind(&CmdActionClientNode::result_callback, this, _1);
  auto future_goal_handle = this->client_ptr_->async_send_goal(goal_msg, send_goal_options);
  auto goal_handle = future_goal_handle.get();
  if (goal_handle == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Sending goal(request_id=%lu, command_id=%s) failed",
         request_id, StringUtil::cmd_to_string(command_id).c_str());
    return;
  }
  rclcpp_action::GoalUUID goal_id = goal_handle->get_goal_id();
  request_id_map_.insert(std::pair<rclcpp_action::GoalUUID, uint64_t>(goal_id, request_id));
  cmd_id_map_.insert(std::pair<rclcpp_action::GoalUUID, uint8_t>(goal_id, command_id));
  RCLCPP_INFO(this->get_logger(), "Sending goal(request_id=%lu, command_id=%s)",
         request_id, StringUtil::cmd_to_string(command_id).c_str());
}

void CmdActionClientNode::init_client()
{
  client_ptr_ = rclcpp_action::create_client<CmdAction>(
      this,
      action_name);
}

bool CmdActionClientNode::wait_for_service() {
  uint32_t wait = 0;
  // wait for connectting service
  while (!client_ptr_->wait_for_action_server(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting");
      return false;
      }
      RCLCPP_INFO(logger_, "service not available, waiting again...");

    wait++;
    if (wait >= SERVICE_TIMEOUT_DURATION) {
      RCLCPP_ERROR(logger_, "Wait for service timeout, Exiting.");
      return false;
    }
  }
  return true;
}

void CmdActionClientNode::goal_response_callback(std::shared_future<GoalHandleCmdAction::SharedPtr> future)
{
  bool result_value;
  auto goal_handle = future.get();
  if (!goal_handle) {
    result_value = false;
    if (send_cmd_result_cb_ != nullptr) {
      send_cmd_result_cb_(current_request_id_, current_cmd_, result_value);
    }
    RCLCPP_ERROR(this->get_logger(), "Goal was rejected by server");
    return;
  }

  result_value = true;
  //send cmd execution result to socket

  if (send_cmd_result_cb_ != nullptr) {
    send_cmd_result_cb_(current_request_id_, current_cmd_, result_value);
  }
  RCLCPP_INFO(this->get_logger(), "Goal(request_id=%lu, cmd_id=%s) accepted by server",
              current_request_id_, StringUtil::cmd_to_string(current_cmd_).c_str());
}

void CmdActionClientNode::feedback_callback(
    GoalHandleCmdAction::SharedPtr,
    const std::shared_ptr<const CmdAction::Feedback> feedback)
{
    //feedback->partial_sequence
  RCLCPP_INFO(this->get_logger(), "Feedback was rejected by server");
  // feefback to motion pose

  if (amr_pose_cb_) {
    amr_pose_cb_(feedback->current_pose);
  }
}

void CmdActionClientNode::result_callback(const GoalHandleCmdAction::WrappedResult & result)
{
  bool result_value = false;
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      result_value = result.result->result;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(this->get_logger(), "Goal was aborted");
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_ERROR(this->get_logger(), "Goal was canceled");
      break;
    default:
      RCLCPP_ERROR(this->get_logger(), "Unknown result code");
      break;
  }

  rclcpp_action::GoalUUID goal_id = result.goal_id;
  uint64_t request_id = request_id_map_[goal_id];
  uint8_t cmd_id = cmd_id_map_[goal_id];
  request_id_map_.erase(goal_id);
  cmd_id_map_.erase(goal_id);

  if (amr_cmd_status_cb_ != nullptr) {
    amr_cmd_status_cb_(request_id, cmd_id, result_value);
  }
  RCLCPP_INFO(this->get_logger(), "Goal(request_id=%lu, cmd_id=%s) is completed, result_value=%d",
    request_id, StringUtil::cmd_to_string(cmd_id).c_str(), result_value ? 1: 0);
}

}