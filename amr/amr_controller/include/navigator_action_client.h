/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_NAV_ACTION_CLIENT
#define AMR_CONTROLLER_NAV_ACTION_CLIENT

#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "amr_state_machine.h"
#include <memory>


using PoseStamped = geometry_msgs::msg::PoseStamped;
using Path = nav_msgs::msg::Path;
using FollowPath = nav2_msgs::action::FollowPath;
using P2P = nav2_msgs::action::NavigateToPose;
using GoalHandleFollow = rclcpp_action::ClientGoalHandle<FollowPath>;
using GoalHandleP2P = rclcpp_action::ClientGoalHandle<P2P>;

namespace amr_controller
{
class AMRStateMachine;

class NavigatorActionClient : public rclcpp::Node
{
private:
  PoseStamped temp_pose_;
  Path temp_path_;
  PoseStamped charging_station_;
  std::shared_ptr<AMRStateMachine> state_machine_;

  rclcpp_action::Client<FollowPath>::SharedPtr follow_path_client_ptr_;
  rclcpp_action::Client<P2P>::SharedPtr p2p_client_ptr_;
  rclcpp_action::GoalUUID p2p_uuid_;
  rclcpp_action::GoalUUID follow_uuid_;
  bool is_pausing_ = false;
  bool is_return_charging_ = false;
  std::mutex mtx_;
  std::condition_variable cv_;
  rclcpp::Logger logger_{ rclcpp::get_logger("navigator_action_client") };

  void create_client();
  void p2p_send_goal(void* buffer = NULL);
  void follow_send_goal(void* path);
  void p2p_goal_response_callback(std::shared_future<GoalHandleP2P::SharedPtr> future);
  void follow_goal_response_callback(std::shared_future<GoalHandleFollow::SharedPtr> future);
  void p2p_feedback_callback(GoalHandleP2P::SharedPtr,
    const std::shared_ptr<const P2P::Feedback> feedback);
  void follow_feedback_callback(GoalHandleFollow::SharedPtr,
    const std::shared_ptr<const FollowPath::Feedback> feedback);
  void p2p_result_callback(const GoalHandleP2P::WrappedResult & result);
  void follow_result_callback(const GoalHandleFollow::WrappedResult & result);

  void charging_station_goal_response_callback(
    std::shared_future<GoalHandleP2P::SharedPtr> future);
  void charging_station_feedback_callback(GoalHandleP2P::SharedPtr,
    const std::shared_ptr<const P2P::Feedback> feedback);
  void charging_station_result_callback(const GoalHandleP2P::WrappedResult & result);
  void generate_pose(double& x, double& y, double& z, PoseStamped& pose);

public:
  NavigatorActionClient(
      std::shared_ptr<AMRStateMachine> & state_machine,
	  const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NavigatorActionClient();
  void start_p2p_nav(void* buffer);
  void start_follow_path(void* path);
  void cancel_goal(bool is_p2p, bool is_pause = false);
  void resume_goal(bool is_p2p);
  void navigate_to_charging();

};

}

#endif