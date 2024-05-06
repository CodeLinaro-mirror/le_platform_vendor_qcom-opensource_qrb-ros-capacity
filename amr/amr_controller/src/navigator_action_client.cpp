/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "amr_state_machine.h"
#include "navigator_action_client.h"
#include "cmd_action_server.h"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

namespace amr_controller
{
NavigatorActionClient::NavigatorActionClient(
  std::shared_ptr<AMRStateMachine> & state_machine, const rclcpp::NodeOptions & options)
  : Node("navigator_client", options),
  state_machine_(state_machine)
{
  create_client();
}

NavigatorActionClient::~NavigatorActionClient()
{
}

void NavigatorActionClient::create_client()
{
  this->follow_path_client_ptr_ = rclcpp_action::create_client<FollowPath>(
    this->get_node_base_interface(),
    this->get_node_graph_interface(),
    this->get_node_logging_interface(),
    this->get_node_waitables_interface(),
    "followpath");

  this->p2p_client_ptr_ = rclcpp_action::create_client<P2P>(
    this->get_node_base_interface(),
    this->get_node_graph_interface(),
    this->get_node_logging_interface(),
    this->get_node_waitables_interface(),
    "p2p");
}

void NavigatorActionClient::start_p2p_nav(void* buffer)
{
  p2p_send_goal(buffer);
}

void NavigatorActionClient::start_follow_path(void* path)
{
  follow_send_goal(path);
}

void NavigatorActionClient::follow_send_goal(void* path = NULL)
{
  using namespace std::placeholders;
  auto goal_msg = FollowPath::Goal();
  if (path != NULL){
    temp_path_ = *reinterpret_cast<const Path *>(path);
  }
  goal_msg.path = temp_path_;
  uint32_t len = goal_msg.path.poses.size();
  RCLCPP_INFO(logger_, "follow_path_send_goal(%d)", len);
  auto send_goal_options = rclcpp_action::Client<FollowPath>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    std::bind(&NavigatorActionClient::follow_goal_response_callback, this, _1);
  send_goal_options.feedback_callback =
      std::bind(&NavigatorActionClient::follow_feedback_callback, this, _1, _2);
  send_goal_options.result_callback =
      std::bind(&NavigatorActionClient::follow_result_callback, this, _1);
  this->follow_path_client_ptr_->async_send_goal(goal_msg, send_goal_options);
}

void NavigatorActionClient::p2p_send_goal(void* buffer)
{
  using namespace std::placeholders;
  auto goal_msg = P2P::Goal();
  if (buffer != NULL){
    temp_pose_ = *reinterpret_cast<const PoseStamped *>(buffer);
  }

  double x = temp_pose_.pose.position.x;
  double y = temp_pose_.pose.position.y;
  tf2::Quaternion quat(temp_pose_.pose.orientation.x,
                       temp_pose_.pose.orientation.y,
                       temp_pose_.pose.orientation.z,
                       temp_pose_.pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3 m(quat);
  m.getRPY(roll, pitch, yaw);
  double z = yaw;
  RCLCPP_INFO(logger_, "p2p_send_goal(%f,%f,%f)", x, y, z);

  goal_msg.pose = temp_pose_;
  auto send_goal_options = rclcpp_action::Client<P2P>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    std::bind(&NavigatorActionClient::p2p_goal_response_callback, this, _1);
  send_goal_options.feedback_callback =
      std::bind(&NavigatorActionClient::p2p_feedback_callback, this, _1, _2);
  send_goal_options.result_callback =
      std::bind(&NavigatorActionClient::p2p_result_callback, this, _1);
  this->p2p_client_ptr_->async_send_goal(goal_msg, send_goal_options);
}

void NavigatorActionClient::cancel_goal(bool is_p2p, bool is_pause)
{
  is_pausing_ = is_pause;
  if (is_p2p) {
    this->p2p_client_ptr_->async_cancel_all_goals();
  } else {
    this->follow_path_client_ptr_->async_cancel_all_goals();
  }
}

void NavigatorActionClient::resume_goal(bool is_p2p)
{
  is_pausing_ = false;
  if (is_p2p) {
    p2p_send_goal();
  } else {
    follow_send_goal();
  }
}

void NavigatorActionClient::follow_feedback_callback(
  GoalHandleFollow::SharedPtr,
  const std::shared_ptr<const FollowPath::Feedback> feedback)
{
  RCLCPP_DEBUG(logger_, "[FOLLOW_PATH] Publish feedback");
}

void NavigatorActionClient::p2p_feedback_callback(
  GoalHandleP2P::SharedPtr,
  const std::shared_ptr<const P2P::Feedback> feedback)
{
  RCLCPP_DEBUG(logger_, "[P2P] Publish feedback");
  CmdActionServer::motion_pose_changed(feedback->current_pose);
}

void NavigatorActionClient::p2p_result_callback(const GoalHandleP2P::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      break;
    case rclcpp_action::ResultCode::ABORTED:
      {
        if (is_pausing_) {
          return;
        }
        RCLCPP_ERROR(logger_, "Goal was aborted");
        CmdActionServer::command_status_completed(false);
        state_machine_->process_event(Message::CANCEL);
        return;
      }
    case rclcpp_action::ResultCode::CANCELED:
      {
        if (is_pausing_) {
          return;
        }
        RCLCPP_ERROR(logger_, "Goal was canceled");
        CmdActionServer::command_status_completed(false);
        state_machine_->process_event(Message::CANCEL);
        return;
      }
    default:
      RCLCPP_ERROR(logger_, "Unknown result code");
      return;
    }
  RCLCPP_INFO(logger_, "[P2P] Goal finished!");
  CmdActionServer::command_status_completed(true);
  state_machine_->process_event(Message::P2PNAV_FINISH);
  return;
}

void NavigatorActionClient::follow_result_callback(const GoalHandleFollow::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      break;
    case rclcpp_action::ResultCode::ABORTED:
      {
        if (is_pausing_) {
          return;
        }
        RCLCPP_ERROR(logger_, "Goal was aborted");
        CmdActionServer::command_status_completed(false);
        state_machine_->process_event(Message::CANCEL);
        return;
      }
    case rclcpp_action::ResultCode::CANCELED:
      {
        RCLCPP_ERROR(logger_, "Goal was canceled");
        if (is_pausing_) {
          return;
        }
        CmdActionServer::command_status_completed(false);
        state_machine_->process_event(Message::CANCEL);
        return;
      }
    default:
      RCLCPP_ERROR(logger_, "Unknown result code");
      return;
    }
  RCLCPP_INFO(logger_, "[FOLLOW_PATH] Goal finished!");
  CmdActionServer::command_status_completed(true);
  state_machine_->process_event(Message::FOLLOW_PATH_FINISH);
  return;
}

void NavigatorActionClient::follow_goal_response_callback(
    std::shared_future<GoalHandleFollow::SharedPtr> future)
{
  auto goal_handle = future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(logger_, "Goal was rejected by server");
    CmdActionServer::command_status_completed(false);
    state_machine_->process_event(Message::CANCEL);
  } else {
    RCLCPP_INFO(logger_, "Goal accepted by server, waiting for result");
    follow_uuid_ = goal_handle->get_goal_id();
  }
}

void NavigatorActionClient::p2p_goal_response_callback(
    std::shared_future<GoalHandleP2P::SharedPtr> future)
{
  auto goal_handle = future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(logger_, "Goal was rejected by server");
    CmdActionServer::command_status_completed(false);
    state_machine_->process_event(Message::CANCEL);
  } else {
    RCLCPP_INFO(logger_, "Goal accepted by server, waiting for result");
    p2p_uuid_ = goal_handle->get_goal_id();
  }
}

void NavigatorActionClient::navigate_to_charging()
{
  using namespace std::placeholders;

  auto goal = P2P::Goal();
  double charging_station_x = 0.3;
  double charging_station_y = 0;
  double charging_station_angle = 0;

  generate_pose(charging_station_x, charging_station_y, charging_station_angle, charging_station_);

  RCLCPP_INFO(logger_, "Return charger station(%f,%f,%f)", charging_station_x, charging_station_y, charging_station_angle);

  goal.pose = charging_station_;
  auto send_goal_options = rclcpp_action::Client<P2P>::SendGoalOptions();
  send_goal_options.goal_response_callback =
    std::bind(&NavigatorActionClient::charging_station_goal_response_callback, this, _1);
  send_goal_options.feedback_callback =
      std::bind(&NavigatorActionClient::charging_station_feedback_callback, this, _1, _2);
  send_goal_options.result_callback =
      std::bind(&NavigatorActionClient::charging_station_result_callback, this, _1);
  this->p2p_client_ptr_->async_send_goal(goal, send_goal_options);

  std::unique_lock<std::mutex> lck(mtx_);
  cv_.wait(lck);
}

void NavigatorActionClient::charging_station_goal_response_callback(
    std::shared_future<GoalHandleP2P::SharedPtr> future)
{
  auto goal_handle = future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(logger_, "Goal of going charging station was rejected by server");
    cv_.notify_one();
  } else {
    RCLCPP_INFO(logger_, "Goal of going charging station accepted by server, waiting for result");
  }
}

void NavigatorActionClient::charging_station_feedback_callback(
  GoalHandleP2P::SharedPtr,
  const std::shared_ptr<const P2P::Feedback> feedback)
{
  RCLCPP_DEBUG(logger_, "[Charging station] Publish feedback");
  CmdActionServer::motion_pose_changed(feedback->current_pose);
}

void NavigatorActionClient::charging_station_result_callback(const GoalHandleP2P::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_ERROR(logger_, "Goal was aborted");
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_ERROR(logger_, "Goal was canceled");
      break;
    default:
      RCLCPP_ERROR(logger_, "Unknown result code");
      break;
  }
  RCLCPP_INFO(logger_, "[Charging station] Goal finished!");
  cv_.notify_one();
  return;
}

void NavigatorActionClient::generate_pose(
  double& x, double& y, double& z, PoseStamped& pose)
{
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
}
