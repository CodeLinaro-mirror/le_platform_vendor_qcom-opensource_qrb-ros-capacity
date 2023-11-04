/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef FOLLOW_PATH_ACTION_SERVER_NODE_HPP_
#define FOLLOW_PATH_ACTION_SERVER_NODE_HPP_

#include "nav2_msgs/action/follow_path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "path_planner/follow_path_planner.hpp"

using Pose = geometry_msgs::msg::PoseStamped;
using FollowPath = nav2_msgs::action::FollowPath;
using GoalHandleFollow = rclcpp_action::ServerGoalHandle<FollowPath>;

namespace navigator
{
class FollowPathActionServer : public rclcpp::Node
{
public:
  FollowPathActionServer(std::shared_ptr<FollowPathPlanner> & planner);

  ~FollowPathActionServer();

  void update_current_pose(Pose& pose);

private:
  void init_server();

  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID& uuid,
                                          std::shared_ptr<const FollowPath::Goal> goal);

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFollow> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandleFollow> goal_handle);

  bool is_pose_changed(Pose& pose);

  void receive_navigation_callback(uint64_t request_id, bool result);

  std::shared_ptr<FollowPathPlanner> follow_path_planner_;
  rclcpp_action::Server<FollowPath>::SharedPtr action_server_ptr_;
  std::shared_ptr<GoalHandleFollow> server_global_handle_;
  Pose current_pose_;
  navigator::navigation_completed_func_t navigation_callback_;
  std::map<rclcpp_action::GoalUUID, uint64_t> request_id_map_;
  std::map<uint64_t, std::shared_ptr<GoalHandleFollow>> handle_map_;
};

}  // namespace navigator

#endif  // FOLLOW_PATH_ACTION_SERVER_NODE_HPP_