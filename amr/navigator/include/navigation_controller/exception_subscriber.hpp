/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef NAVIGATION_EXCEPTION_SUBSCRIBER_NODE_HPP_
#define NAVIGATION_EXCEPTION_SUBSCRIBER_NODE_HPP_

#include "amr_interfaces/msg/exception.hpp"
#include "rclcpp/rclcpp.hpp"
#include "path_planner/global_path_planner.hpp"
#include "path_planner/follow_path_planner.hpp"

using Exception = amr_interfaces::msg::Exception;


namespace navigator
{
class ExceptionSubscriber : public rclcpp::Node
{
public:
  ExceptionSubscriber(
    std::shared_ptr<GlobalPathPlanner> & global_path_planner,
    std::shared_ptr<FollowPathPlanner> & follow_path_planner
  );

  ~ExceptionSubscriber();

private:
  void init_subscriber();

  void topic_callback(const Exception::SharedPtr msg);
  void laser_callback(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);

  rclcpp::Subscription<Exception>::SharedPtr subscriber_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  std::shared_ptr<GlobalPathPlanner> global_path_planner_;
  std::shared_ptr<FollowPathPlanner> follow_path_planner_;
  bool emergency_braking_;
};

}  // namespace navigator

#endif  // NAVIGATION_EXCEPTION_SUBSCRIBER_NODE_HPP_