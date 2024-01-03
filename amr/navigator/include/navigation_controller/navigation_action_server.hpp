/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_ACTION_SERVER_NODE_HPP_
#define NAVIGATION_ACTION_SERVER_NODE_HPP_

#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "path_planner/global_path_planner.hpp"

using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigate = rclcpp_action::ServerGoalHandle<Navigate>;
using Pose = geometry_msgs::msg::PoseStamped;

namespace navigator
{
class NavigationActionServer : public rclcpp::Node
{
public:
  NavigationActionServer(
    std::shared_ptr<GlobalPathPlanner> & planner
  );

  ~NavigationActionServer();

  void update_current_pose(Pose pose);

private:
  void init_server();

  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID& uuid,
                                          std::shared_ptr<const Navigate::Goal> goal);

  rclcpp_action::CancelResponse
  handle_cancel(const std::shared_ptr<GoalHandleNavigate> goal_handle);

  void handle_accepted(const std::shared_ptr<GoalHandleNavigate> goal_handle);

  void parse_goal_to_pose();

  bool is_pose_changed(Pose pose);

  void receive_navigation_callback(uint64_t request_id, bool result);

  void receive_rviz_goal(const Pose::SharedPtr pose);

  rclcpp_action::Server<Navigate>::SharedPtr action_server_ptr_;
  std::shared_ptr<GoalHandleNavigate> server_global_handle_;
  std::shared_ptr<GlobalPathPlanner> global_path_planner_;
  Pose current_pose_;

  navigator::navigation_completed_func_t navigation_callback_;

  std::map<rclcpp_action::GoalUUID, uint64_t> request_id_map_;
  std::map<uint64_t, std::shared_ptr<GoalHandleNavigate>> handle_map_;

  rclcpp::Subscription<Pose>::SharedPtr rviz_subscriber_;
};

}  // namespace navigator

#endif  // NAVIGATION_ACTION_SERVER_NODE_HPP_