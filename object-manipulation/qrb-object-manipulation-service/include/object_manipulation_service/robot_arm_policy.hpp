// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef RV_ACTION_SAMPLE_POLICY_ROS2_H
#define RV_ACTION_SAMPLE_POLICY_ROS2_H

#include "object_manipulation_service/ros2_action_policy.hpp"
#include "object_manipulation_service/robot_algorithms.hpp"
#include "manipulator_interfaces/action/manipulator.hpp"

template <>
class rvActionPolicy<manipulator_interfaces::action::Manipulator, rm::RetailManipulator>
{
public:
    using RvAction = manipulator_interfaces::action::Manipulator;
    using GoalHandleAction = rclcpp_action::ServerGoalHandle<RvAction>;

    rvActionPolicy(rclcpp::Node* node) : node_(node) {}

    static rclcpp_action::GoalResponse handle_goal(
        rclcpp::Node* node, rm::RetailManipulator* alg,
        const rclcpp_action::GoalUUID& uuid,
        std::shared_ptr<const RvAction::Goal> goal)
    {
        (void)uuid;
        RCLCPP_INFO(node->get_logger(), "Received goal request, need to grasp %s, count is %d", goal->obj_type.c_str(), goal->obj_num);

        if (goal->obj_num <= 0)
        {
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    static rclcpp_action::CancelResponse handle_cancel(rclcpp::Node* node, rm::RetailManipulator* alg, const std::shared_ptr<GoalHandleAction> goal_handle)
    {
        RCLCPP_INFO(node->get_logger(), "Received request to cancel goal");
        (void)goal_handle;
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    static void handle_accepted(rclcpp::Node* node, rm::RetailManipulator* alg, const std::shared_ptr<GoalHandleAction> goal_handle)
    {
        using namespace std::placeholders;

        std::thread([alg, goal_handle]() {alg->action_execute(goal_handle); }).detach();
    }

private:
    rclcpp::Node* node_;
};

#endif
