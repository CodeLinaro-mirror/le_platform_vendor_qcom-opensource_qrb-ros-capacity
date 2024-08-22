// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef ROS2_RV_ACTION_POLICY_H
#define ROS2_RV_ACTION_POLICY_H

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

template <typename Action, typename Alg>
class rvActionPolicy {
 public:
  using GoalHandleAction = rclcpp_action::ServerGoalHandle<Action>;

  static rclcpp_action::GoalResponse handle_goal(
      rclcpp::Node* node, Alg* alg, const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const typename Action::Goal> goal);

  static rclcpp_action::CancelResponse handle_cancel(
      rclcpp::Node* node, Alg* alg,
      const std::shared_ptr<GoalHandleAction> goal_handle);

  static void handle_accepted(
      rclcpp::Node* node, Alg* alg,
      const std::shared_ptr<GoalHandleAction> goal_handle);
};

#endif
