/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "twist_publisher.hpp"

namespace navigator
{
TwistPublisher::TwistPublisher(const rclcpp::NodeOptions& options) : Node("twist_pub", options)
{
  init_publisher();
}

TwistPublisher::~TwistPublisher()
{
  RCLCPP_DEBUG(logger_, "Destructor TwistPublisher object");
}

void TwistPublisher::init_publisher()
{
  RCLCPP_DEBUG(logger_, "init twist publisher");
  pub_ = create_publisher<geometry_msgs::msg::Twist>("/qti_amr_ros2_control/cmd_vel", 10);
}

void TwistPublisher::send_velocity(geometry_msgs::msg::Twist& velocity)
{
  RCLCPP_INFO(logger_, "send velocity(%.2f, %.2f, %.2f) to robot", velocity.linear.x,
               velocity.linear.y, velocity.angular.z);
  pub_->publish(velocity);
}

}  // namespace navigator